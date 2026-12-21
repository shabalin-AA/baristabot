// Робот через ROS 2 MoveIt (rclnodejs): MoveGroup action на /move_action.
// rclnodejs импортируется динамически внутри createMoveItRobot, чтобы модуль
// можно было импортировать в тестах без установленного ROS.

import { readPositionsConfig } from './mock_robot.mjs';

const ARM = 'left';
const GROUP = `${ARM}_arm`;
const BASE_LINK = `openarm_${ARM}_base_link`;
const EE_LINK = `openarm_${ARM}_ee_base_link`;
const NODE_NAME = 'barista_moveit_client';
const ACTION_NAME = '/move_action';

const DEFAULT_MOVE_TIMEOUT_MS = 30_000;
const DEFAULT_SERVER_TIMEOUT_MS = 15_000;
const DEFAULT_JOINT_STATE_TIMEOUT_MS = 10_000;

const PLANNING_ATTEMPTS = 5;
const ALLOWED_PLANNING_TIME = 5.0;
const VELOCITY_SCALING = 0.5;
const ACCELERATION_SCALING = 0.5;
const POSITION_TOLERANCE = 0.001;
const ORIENTATION_TOLERANCE = 0.01;

const ERROR_CODES = {
  SUCCESS: 1,
  COLLISION: -11,
  NO_IK_SOLUTION: -31,
};

const TIMEOUT_SENTINEL = Symbol('timeout');
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

function robotError(code, message) {
  const err = new Error(message);
  err.code = code;
  return err;
}

// Полинг условия с очисткой таймера: таймер не должен держать event loop.
function waitUntil(predicate, timeoutMs) {
  if (predicate()) return Promise.resolve(true);
  return new Promise((resolve) => {
    const started = Date.now();
    let timerId = null;
    let settled = false;
    const finish = (value) => {
      if (settled) return;
      settled = true;
      if (timerId !== null) clearTimeout(timerId);
      resolve(value);
    };
    const tick = () => {
      if (predicate()) return finish(true);
      if (Date.now() - started >= timeoutMs) return finish(false);
      timerId = setTimeout(tick, Math.min(25, Math.max(1, timeoutMs)));
    };
    timerId = setTimeout(tick, Math.min(25, Math.max(1, timeoutMs)));
  });
}

/**
 * @param {object} [options]
 * @param {object} [options.positions] готовые позиции (для тестов)
 * @param {object} [options.config] { positions, actions } — по умолчанию из config/positions.json
 * @param {boolean} [options.log] печатать вызовы в консоль (по умолчанию true)
 * @param {object} [options.rclnodejs] готовый модуль rclnodejs (для тестов)
 * @param {Function} [options.importRclnodejs] загрузчик rclnodejs (для тестов)
 * @param {number} [options.moveTimeoutMs] таймаут выполнения движения (30 сек)
 * @param {number} [options.serverTimeoutMs] ожидание action-сервера (15 сек)
 * @param {number} [options.jointStateTimeoutMs] ожидание /joint_states (10 сек)
 * @param {number} [options.gripperMs] длительность мок-операции gripper (300 мс)
 * @param {string[]} [options.trace] внешний массив трассы (используется фасадом)
 * @returns {Promise<object>} RobotClient
 */
export async function createMoveItRobot(options = {}) {
  const log = options.log ?? true;
  const trace = options.trace ?? [];
  const record = (event) => {
    trace.push(event);
    if (log) console.log(`[moveit_robot] ${event}`);
  };

  const moveTimeoutMs = options.moveTimeoutMs ?? DEFAULT_MOVE_TIMEOUT_MS;
  const serverTimeoutMs = options.serverTimeoutMs ?? DEFAULT_SERVER_TIMEOUT_MS;
  const jointStateTimeoutMs = options.jointStateTimeoutMs ?? DEFAULT_JOINT_STATE_TIMEOUT_MS;
  const gripperMs = options.gripperMs ?? 300;

  // Конфиг подгружается лениво и один раз — как в mock_robot.
  let config = { positions: {}, actions: {} };
  let configReady = null;
  async function loadConfig() {
    if (configReady === null) {
      const source = options.config ?? readPositionsConfig();
      configReady = Promise.resolve(source).then((cfg) => {
        config = cfg ?? { positions: {}, actions: {} };
      });
    }
    return configReady;
  }
  const actionMs = (name) => config.actions?.[name] ?? 100;
  const getPositions = () => options.positions ?? config.positions ?? {};

  // 1. Динамический импорт rclnodejs: модуль не должен тянуть ROS при импорте.
  let rcl;
  try {
    if (options.rclnodejs) {
      rcl = options.rclnodejs;
    } else if (typeof options.importRclnodejs === 'function') {
      rcl = await options.importRclnodejs();
    } else {
      const mod = await import('rclnodejs');
      rcl = mod.default ?? mod;
    }
    if (rcl?.default && typeof rcl.init !== 'function') rcl = rcl.default;
  } catch (err) {
    throw robotError('NOT_READY', `rclnodejs недоступен: ${err?.message ?? err}`);
  }
  if (!rcl || typeof rcl.init !== 'function') {
    throw robotError('NOT_READY', 'rclnodejs недоступен: модуль не инициализирован');
  }

  try {
    await rcl.init();
  } catch (err) {
    throw robotError('NOT_READY', `rclnodejs.init: ${err?.message ?? err}`);
  }

  let node = null;
  let actionClient = null;
  let subscription = null;
  let MoveGroup = null;
  let latestJointState = null;
  let spinning = false;
  let broken = false;
  let destroyed = false;
  const activeHandleRef = { current: null };
  const pendingRejects = new Set();

  async function cleanup() {
    try { actionClient?.destroy?.(); } catch { /* ignore */ }
    try { subscription?.destroy?.(); } catch { /* ignore */ }
    try { if (spinning) node?.stop?.(); } catch { /* ignore */ }
    try { node?.destroy?.(); } catch { /* ignore */ }
    try { await rcl.shutdown?.(); } catch { /* ignore */ }
  }

  try {
    node = rcl.createNode(NODE_NAME);
    MoveGroup = rcl.require('moveit_msgs/action/MoveGroup');
    const JointState = rcl.require('sensor_msgs/msg/JointState');

    const jointStateQos = new rcl.QoS(
      rcl.QoS.HistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST,
      1,
      rcl.QoS.ReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    );
    subscription = node.createSubscription(JointState, '/joint_states', jointStateQos, (msg) => {
      latestJointState = msg;
    });

    actionClient = new rcl.ActionClient(node, MoveGroup, ACTION_NAME);

    try {
      const spinResult = rcl.spin(node);
      spinning = true;
      if (spinResult && typeof spinResult.catch === 'function') {
        spinResult.catch((err) => {
          broken = true;
          console.error('MoveIt spin:', err);
        });
      }
    } catch (err) {
      throw robotError('HARDWARE', `rclnodejs spin: ${err?.message ?? err}`);
    }

    const serverReady = await actionClient.waitForServer(serverTimeoutMs);
    if (!serverReady) {
      throw robotError('NOT_READY', `Action-сервер ${ACTION_NAME} недоступен за ${serverTimeoutMs} мс`);
    }

    const gotJointState = await waitUntil(() => latestJointState !== null, jointStateTimeoutMs);
    if (!gotJointState) {
      throw robotError('HARDWARE', `Нет данных /joint_states за ${jointStateTimeoutMs} мс`);
    }
  } catch (err) {
    await cleanup();
    throw err?.code ? err : robotError('NOT_READY', err?.message ?? String(err));
  }

  function ensureUsable() {
    if (destroyed) throw robotError('NOT_READY', 'Робот остановлен');
    if (broken) throw robotError('HARDWARE', 'Связь с ROS потеряна');
  }

  function positionName(position) {
    const positions = getPositions();
    const direct = Object.keys(positions).find((k) => positions[k] === position);
    if (direct) return direct;
    return Object.keys(positions).find((k) => {
      const p = positions[k];
      return p && p.x === position?.x && p.y === position?.y && p.z === position?.z;
    });
  }

  function buildGoal(position, jointState) {
    const quat = {
      x: position.qx ?? 0.0,
      y: position.qy ?? 0.0,
      z: position.qz ?? 0.0,
      w: position.qw ?? 1.0,
    };

    const goal = new MoveGroup.Goal();
    const request = goal.request;

    request.group_name = GROUP;
    request.workspace_parameters.header.frame_id = BASE_LINK;
    request.workspace_parameters.min_corner = { x: -1.0, y: -1.0, z: -1.0 };
    request.workspace_parameters.max_corner = { x: 1.0, y: 1.0, z: 1.0 };

    request.start_state.joint_state = {
      name: Array.from(jointState.name ?? []),
      position: Array.from(jointState.position ?? []),
      velocity: Array.from(jointState.velocity ?? []),
      effort: Array.from(jointState.effort ?? []),
    };

    request.goal_constraints = [{
      position_constraints: [{
        header: { frame_id: BASE_LINK },
        link_name: EE_LINK,
        target_point_offset: { x: 0.0, y: 0.0, z: 0.0 },
        constraint_region: {
          primitives: [{ type: 2, dimensions: [POSITION_TOLERANCE] }],
          primitive_poses: [{
            position: { x: position.x, y: position.y, z: position.z },
            orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
          }],
        },
      }],
      orientation_constraints: [{
        header: { frame_id: BASE_LINK },
        link_name: EE_LINK,
        orientation: quat,
        absolute_x_axis_tolerance: ORIENTATION_TOLERANCE,
        absolute_y_axis_tolerance: ORIENTATION_TOLERANCE,
        absolute_z_axis_tolerance: ORIENTATION_TOLERANCE,
        parameterization: 0,
      }],
    }];

    request.path_constraints = {};
    request.num_planning_attempts = PLANNING_ATTEMPTS;
    request.allowed_planning_time = ALLOWED_PLANNING_TIME;
    request.max_velocity_scaling_factor = VELOCITY_SCALING;
    request.max_acceleration_scaling_factor = ACCELERATION_SCALING;
    request.planner_id = '';
    request.pipeline_id = '';

    goal.planning_options.plan_only = false;
    goal.planning_options.look_around = false;
    goal.planning_options.replan = false;
    return goal;
  }

  async function moveToInternal(position, recordEvent = true) {
    ensureUsable();
    await loadConfig();
    if (recordEvent) {
      record(`moveTo ${positionName(position) ?? JSON.stringify(position)}`);
    }
    if (!position || typeof position !== 'object'
      || typeof position.x !== 'number' || typeof position.y !== 'number' || typeof position.z !== 'number') {
      throw robotError('UNREACHABLE', 'Некорректная целевая позиция');
    }
    const jointState = latestJointState;
    if (!jointState) {
      throw robotError('HARDWARE', 'Нет данных /joint_states');
    }

    const goal = buildGoal(position, jointState);
    let handle;
    try {
      handle = await actionClient.sendGoal(goal);
    } catch (err) {
      throw robotError('HARDWARE', `sendGoal: ${err?.message ?? err}`);
    }
    if (typeof handle?.isAccepted === 'function' && !handle.isAccepted()) {
      throw robotError('HARDWARE', 'Цель отклонена MoveIt');
    }

    activeHandleRef.current = handle;
    let timeoutId = null;
    let rejectPending = null;
    const pending = new Promise((_, reject) => {
      rejectPending = reject;
    });
    pendingRejects.add(rejectPending);

    let result;
    try {
      const timeout = new Promise((resolve) => {
        timeoutId = setTimeout(() => resolve(TIMEOUT_SENTINEL), moveTimeoutMs);
      });
      result = await Promise.race([handle.getResult(), timeout, pending]);
    } catch (err) {
      if (err?.code) throw err;
      throw robotError('HARDWARE', `Ожидание результата MoveIt: ${err?.message ?? err}`);
    } finally {
      if (timeoutId !== null) clearTimeout(timeoutId);
      pendingRejects.delete(rejectPending);
      activeHandleRef.current = null;
    }

    if (result === TIMEOUT_SENTINEL) {
      try { await Promise.resolve(handle.cancelGoal?.()); } catch { /* ignore */ }
      throw robotError('TIMEOUT', `Движение не уложилось в таймаут ${moveTimeoutMs} мс`);
    }

    const code = result?.error_code?.val;
    if (code === ERROR_CODES.SUCCESS) return;
    if (code === ERROR_CODES.NO_IK_SOLUTION) {
      throw robotError('UNREACHABLE', `IK не нашёл решение (код MoveIt ${code})`);
    }
    if (code === ERROR_CODES.COLLISION) {
      throw robotError('COLLISION', `Коллизия при планировании (код MoveIt ${code})`);
    }
    throw robotError('HARDWARE', `MoveIt завершился с кодом ${code}`);
  }

  return {
    trace,

    async moveTo(position) {
      await moveToInternal(position, true);
    },

    async closeGripper() {
      ensureUsable();
      await loadConfig();
      record('closeGripper');
      await sleep(gripperMs);
    },

    async openGripper() {
      ensureUsable();
      await loadConfig();
      record('openGripper');
      await sleep(gripperMs);
    },

    async pressButton() {
      ensureUsable();
      await loadConfig();
      record('pressButton');
      await sleep(actionMs('press_brew'));
    },

    async waitFor(amount, unit = 'volume_l') {
      ensureUsable();
      await loadConfig();
      const perMs = unit === 'volume_l' ? 1000 : 10;
      const ms = Math.min(5000, Math.round((amount ?? 0) * perMs));
      record(`waitFor ${amount} ${unit} (~${ms}ms)`);
      await sleep(Math.max(0, ms));
    },

    async home() {
      ensureUsable();
      await loadConfig();
      record('home');
      const homePosition = getPositions().home;
      if (!homePosition) {
        throw robotError('HARDWARE', 'Позиция home не задана в конфиге');
      }
      await moveToInternal(homePosition, false);
    },

    async destroy() {
      if (destroyed) return;
      destroyed = true;
      const handle = activeHandleRef.current;
      if (handle) {
        try { await Promise.resolve(handle.cancelGoal?.()); } catch { /* ignore */ }
      }
      for (const reject of [...pendingRejects]) {
        reject(robotError('NOT_READY', 'Робот остановлен'));
      }
      pendingRejects.clear();
      await cleanup();
    },
  };
}
