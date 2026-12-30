// Робот через ROS 2: команды уходят в Python-ноду (robot/robot_node.py) по
// топику /barista/execute_order, статусы приходят в /barista/order_status.
// rclnodejs импортируется динамически внутри createRosRobot, чтобы модуль
// можно было импортировать в тестах без установленного ROS.

import { readPositionsConfig } from './mock_robot.mjs';

const NODE_NAME = 'barista_robot_client';
const EXECUTE_TOPIC = '/barista/execute_order';
const STATUS_TOPIC = '/barista/order_status';
const MESSAGE_TYPE = 'std_msgs/msg/String';

// Python-нода сама ждёт выполнение движения до 30 сек; клиент даёт запас.
const DEFAULT_COMMAND_TIMEOUT_MS = 35_000;
// Захват и постановка дольше: генерация кандидатов (веер IK) + 3-5 движений.
// Значение должно превышать суммарное planning.execution_timeout_sec ноды.
const DEFAULT_GRASP_TIMEOUT_MS = 120_000;

const SUCCESS_STATUSES = new Set([
  'move_completed',
  'home_completed',
  'gripper_closed',
  'gripper_opened',
  'button_pressed',
  'wait_completed',
  'pick_completed',
  'place_completed',
  'release_completed',
  'completed',
  'ok',
]);

function isSuccessStatus(status) {
  return SUCCESS_STATUSES.has(status) || status.endsWith('_completed');
}

function isFailureStatus(status) {
  return status === 'error'
    || status === 'unknown_command'
    || status.includes('failed');
}

function robotError(code, message) {
  const err = new Error(message);
  err.code = code;
  return err;
}

/**
 * @param {object} [options]
 * @param {object} [options.positions] готовые позиции (для тестов)
 * @param {object} [options.config] { positions, actions } — по умолчанию из config/positions.json
 * @param {boolean} [options.log] печатать вызовы в консоль (по умолчанию true)
 * @param {object} [options.rclnodejs] готовый модуль rclnodejs (для тестов)
 * @param {Function} [options.importRclnodejs] загрузчик rclnodejs (для тестов)
 * @param {number} [options.commandTimeoutMs] таймаут ответа ноды (35 сек)
 * @param {number} [options.graspTimeoutMs] таймаут команд захвата (120 сек)
 * @param {string[]} [options.trace] внешний массив трассы (используется фасадом)
 * @returns {Promise<object>} RobotClient
 */
export async function createRosRobot(options = {}) {
  const log = options.log ?? true;
  const trace = options.trace ?? [];
  const record = (event) => {
    trace.push(event);
    if (log) console.log(`[ros_robot] ${event}`);
  };

  const commandTimeoutMs = options.commandTimeoutMs ?? DEFAULT_COMMAND_TIMEOUT_MS;
  const graspTimeoutMs = options.graspTimeoutMs ?? DEFAULT_GRASP_TIMEOUT_MS;

  // Конфиг нужен только для имени позиции в trace — как в mock_robot.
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
  let publisher = null;
  let subscription = null;
  let StringMsg = null;
  let spinning = false;
  let broken = false;
  let destroyed = false;
  const pendingCommands = new Map();
  let nextCommandId = 0;

  function rejectAllPending(err) {
    for (const pending of pendingCommands.values()) {
      if (pending.timer !== null) clearTimeout(pending.timer);
      pending.reject(err);
    }
    pendingCommands.clear();
  }

  async function cleanup() {
    try { subscription?.destroy?.(); } catch { /* ignore */ }
    try { publisher?.destroy?.(); } catch { /* ignore */ }
    try { if (spinning) node?.stop?.(); } catch { /* ignore */ }
    try { node?.destroy?.(); } catch { /* ignore */ }
    try { await rcl.shutdown?.(); } catch { /* ignore */ }
  }

  function handleStatusMessage(msg) {
    let status;
    try {
      status = JSON.parse(msg?.data ?? '');
    } catch (err) {
      if (log) console.error(`[ros_robot] некорректный статус: ${err?.message ?? err}`);
      return;
    }
    if (!status || typeof status !== 'object') return;

    const name = String(status.status ?? '');
    let pending;
    if (status.id !== undefined && status.id !== null) {
      pending = pendingCommands.get(status.id);
      if (!pending) return; // чужой или устаревший статус
    } else {
      // Совместимость с нодой без id: статус относится к самой старой команде.
      pending = pendingCommands.values().next().value;
      if (!pending) return;
    }

    if (isFailureStatus(name)) {
      pendingCommands.delete(pending.id);
      if (pending.timer !== null) clearTimeout(pending.timer);
      const message = status.message || `Команда ${pending.action} не выполнена: ${name}`;
      pending.reject(robotError(status.code ?? 'HARDWARE', message));
      return;
    }
    if (isSuccessStatus(name)) {
      pendingCommands.delete(pending.id);
      if (pending.timer !== null) clearTimeout(pending.timer);
      pending.resolve();
    }
  }

  try {
    node = rcl.createNode(NODE_NAME);
    StringMsg = rcl.require(MESSAGE_TYPE);
    publisher = node.createPublisher(StringMsg, EXECUTE_TOPIC);
    subscription = node.createSubscription(StringMsg, STATUS_TOPIC, handleStatusMessage);

    try {
      const spinResult = rcl.spin(node);
      spinning = true;
      if (spinResult && typeof spinResult.catch === 'function') {
        spinResult.catch((err) => {
          if (destroyed) return;
          broken = true;
          console.error('ROS robot client spin:', err);
          rejectAllPending(robotError('HARDWARE', 'Связь с ROS потеряна'));
        });
      }
    } catch (err) {
      throw robotError('HARDWARE', `rclnodejs spin: ${err?.message ?? err}`);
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

  function sendCommand(action, params, timeoutMs = commandTimeoutMs) {
    ensureUsable();
    const id = ++nextCommandId;
    return new Promise((resolve, reject) => {
      const pending = { id, action, resolve, reject, timer: null };
      pendingCommands.set(id, pending);
      pending.timer = setTimeout(() => {
        if (!pendingCommands.has(id)) return;
        pendingCommands.delete(id);
        reject(robotError('TIMEOUT', `Команда ${action} не выполнена за ${timeoutMs} мс`));
      }, timeoutMs);
      pending.timer.unref?.();

      try {
        const msg = new StringMsg();
        msg.data = JSON.stringify({ id, action, params });
        publisher.publish(msg);
      } catch (err) {
        if (pending.timer !== null) clearTimeout(pending.timer);
        pendingCommands.delete(id);
        reject(robotError('HARDWARE', `publish ${action}: ${err?.message ?? err}`));
      }
    });
  }

  return {
    trace,

    async moveTo(position) {
      ensureUsable();
      await loadConfig();
      record(`moveTo ${positionName(position) ?? JSON.stringify(position)}`);
      if (!position || typeof position !== 'object'
        || typeof position.x !== 'number' || typeof position.y !== 'number' || typeof position.z !== 'number') {
        throw robotError('UNREACHABLE', 'Некорректная целевая позиция');
      }
      await sendCommand('move_to', {
        x: position.x,
        y: position.y,
        z: position.z,
        qx: position.qx ?? 0.0,
        qy: position.qy ?? 0.0,
        qz: position.qz ?? 0.0,
        qw: position.qw ?? 1.0,
      });
    },

    async closeGripper() {
      ensureUsable();
      record('closeGripper');
      await sendCommand('close_gripper', {});
    },

    async openGripper() {
      ensureUsable();
      record('openGripper');
      await sendCommand('open_gripper', {});
    },

    async pressButton() {
      ensureUsable();
      record('pressButton');
      await sendCommand('press_button', {});
    },

    /**
     * Взять объект из сцены (pick: pre-grasp → grasp → attach → lift).
     * @param {object} [options2]
     * @param {string} options2.objectId имя объекта в секции scene конфига (напр. 'cup')
     * @param {string} [options2.graspMode] 'side' (по умолчанию) или 'top'
     * @param {{x:number,y:number,z:number}} [options2.placeTarget] цель постановки в base_link
     * @param {boolean} [options2.reset] вернуть объект в исходную точку перед захватом (по умолчанию true)
     */
    async pick(options2 = {}) {
      ensureUsable();
      const objectId = options2.objectId ?? 'cup';
      record(`pick ${objectId}${options2.graspMode ? ` (${options2.graspMode})` : ''}`);
      await sendCommand('pick', {
        object_id: objectId,
        grasp_mode: options2.graspMode ?? 'side',
        ...(options2.placeTarget ? { place_target: options2.placeTarget } : {}),
        reset: options2.reset ?? true,
      }, graspTimeoutMs);
    },

    /**
     * Поставить поднятый объект в целевую точку и отпустить его.
     * @param {object} [options2]
     * @param {{x:number,y:number,z:number}} [options2.target] цель в base_link
     * @param {string} [options2.objectId] объект (по умолчанию последний взятый)
     * @param {boolean} [options2.teleport] доставить тело в симулятор (по умолчанию из конфига)
     */
    async place(options2 = {}) {
      ensureUsable();
      const name = positionName(options2.target);
      record(`place ${name ?? JSON.stringify(options2.target ?? {})}`);
      await sendCommand('place', {
        ...(options2.target ? { target: options2.target } : {}),
        ...(options2.objectId ? { object_id: options2.objectId } : {}),
        ...(options2.teleport === undefined ? {} : { teleport: options2.teleport }),
      }, graspTimeoutMs);
    },

    /** Отпустить объект на месте (detach + открыть гриппер). */
    async release(objectId) {
      ensureUsable();
      record(`release ${objectId ?? '(последний)'}`);
      await sendCommand('release', objectId ? { object_id: objectId } : {}, graspTimeoutMs);
    },

    // Дозирование: Python-нода спит столько же, сколько мок-робот
    // (1 л ≈ 1000 мс, 1 шот ≈ 10 мс), но не дольше 5 секунд.
    async waitFor(amount, unit = 'volume_l') {
      ensureUsable();
      const perMs = unit === 'volume_l' ? 1000 : 10;
      const ms = Math.min(5000, Math.round((amount ?? 0) * perMs));
      record(`waitFor ${amount} ${unit} (~${ms}ms)`);
      await sendCommand('wait', { seconds: Math.max(0, ms) / 1000 });
    },

    async home() {
      ensureUsable();
      record('home');
      await sendCommand('home', {});
    },

    async destroy() {
      if (destroyed) return;
      destroyed = true;
      rejectAllPending(robotError('NOT_READY', 'Робот остановлен'));
      await cleanup();
    },
  };
}
