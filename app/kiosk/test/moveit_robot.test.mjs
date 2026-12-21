// Тесты MoveIt-клиента (ops/moveit_robot.mjs). rclnodejs не требуется: модуль
// подставляется через options.rclnodejs / options.importRclnodejs, таймауты —
// заведомо короткие, конфиг — in-memory.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createMoveItRobot } from '../ops/moveit_robot.mjs';
import { assertRobotClient, createRobot } from '../ops/robot.mjs';

const POSITIONS = {
  home: { x: 0.0, y: 0.123, z: -0.436, qx: 0, qy: 0, qz: 0, qw: 1 },
  coffeeMachine: { x: 0.36, y: 0.05, z: -0.25, qx: 0, qy: 0, qz: 0, qw: 1 },
};
const FAST_CONFIG = { positions: POSITIONS, actions: { press_brew: 5 } };

const JOINT_STATE = {
  name: ['openarm_left_joint1'],
  position: [0.1],
  velocity: [0.0],
  effort: [0.0],
};

const TIMINGS = {
  gripperMs: 1,
  moveTimeoutMs: 200,
  serverTimeoutMs: 50,
  jointStateTimeoutMs: 50,
};

// Подставной rclnodejs: те же точки входа (init/spin/require/QoS/ActionClient),
// что используются в moveit_robot.mjs, плюс доступ к состоянию для проверок.
function createFakeRcl(opts = {}) {
  const state = {
    inited: false,
    shutdown: false,
    nodeName: null,
    spun: false,
    stopped: false,
    nodeDestroyed: false,
    subscription: null,
    subDestroyed: false,
    actionClientName: null,
    actionClientDestroyed: false,
    serverWaitMs: null,
    goals: [],
    cancels: 0,
  };

  class FakeQoS {
    constructor(history, depth, reliability) {
      this.history = history;
      this.depth = depth;
      this.reliability = reliability;
    }
  }
  FakeQoS.HistoryPolicy = { RMW_QOS_POLICY_HISTORY_KEEP_LAST: 1 };
  FakeQoS.ReliabilityPolicy = { RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT: 2 };

  class Goal {
    constructor() {
      this.request = {
        group_name: '',
        workspace_parameters: { header: { frame_id: '' }, min_corner: {}, max_corner: {} },
        start_state: { joint_state: { name: [], position: [], velocity: [], effort: [] } },
        goal_constraints: [],
        path_constraints: {},
        planner_id: '',
        pipeline_id: '',
      };
      this.planning_options = { plan_only: false, look_around: false, replan: false };
    }
  }

  class JointStateMsg {}

  const node = {
    createSubscription(type, topic, qos, cb) {
      state.subscription = { type, topic, qos };
      if (!opts.jointStateNever) {
        setTimeout(() => cb(opts.jointState ?? JOINT_STATE), opts.jointStateDelayMs ?? 0);
      }
      return { destroy() { state.subDestroyed = true; } };
    },
    stop() { state.stopped = true; },
    destroy() { state.nodeDestroyed = true; },
  };

  class ActionClient {
    constructor(_node, _moveGroup, name) {
      state.actionClientName = name;
    }

    async waitForServer(ms) {
      state.serverWaitMs = ms;
      return opts.serverAvailable ?? true;
    }

    async sendGoal(goal) {
      state.goals.push(goal);
      if (opts.sendGoal) return opts.sendGoal(state);
      const result = opts.result ?? { error_code: { val: 1 } };
      return {
        isAccepted: () => opts.acceptGoal ?? true,
        getResult: async () => result,
        cancelGoal: async () => { state.cancels += 1; },
        isSucceeded: () => result?.error_code?.val === 1,
      };
    }

    destroy() { state.actionClientDestroyed = true; }
  }

  const rclnodejs = {
    QoS: FakeQoS,
    async init() { state.inited = true; },
    async shutdown() { state.shutdown = true; },
    createNode(name) {
      state.nodeName = name;
      return node;
    },
    require(name) {
      if (name.includes('MoveGroup')) return { Goal };
      if (name.includes('JointState')) return JointStateMsg;
      throw new Error(`Неизвестный тип сообщения: ${name}`);
    },
    ActionClient,
    spin() {
      state.spun = true;
      if (opts.spinThrows) throw new Error('spin crashed');
    },
  };

  return { rclnodejs, state };
}

async function createRobotWith(rclOpts = {}, robotOpts = {}) {
  const fake = createFakeRcl(rclOpts);
  const robot = await createMoveItRobot({
    rclnodejs: fake.rclnodejs,
    config: FAST_CONFIG,
    log: false,
    ...TIMINGS,
    ...robotOpts,
  });
  return { robot, state: fake.state };
}

test('инициализация: node, подписка на /joint_states, action client, spin', async () => {
  const { robot, state } = await createRobotWith();
  assertRobotClient(robot);
  assert.ok(Array.isArray(robot.trace));
  assert.equal(state.nodeName, 'barista_moveit_client');
  assert.equal(state.inited, true);
  assert.equal(state.spun, true);
  assert.equal(state.subscription.topic, '/joint_states');
  assert.equal(state.subscription.qos.depth, 1, 'QoS joint_states: depth 1');
  assert.equal(
    state.subscription.qos.reliability,
    2,
    'QoS joint_states: best_effort (RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)',
  );
  assert.equal(state.actionClientName, '/move_action');
  assert.equal(state.serverWaitMs, TIMINGS.serverTimeoutMs);
  await robot.destroy();
});

test('moveTo: цель MoveGroup строится по спецификации', async () => {
  const { robot, state } = await createRobotWith();
  await robot.moveTo(POSITIONS.coffeeMachine);

  assert.equal(state.goals.length, 1);
  const goal = state.goals[0];
  assert.equal(goal.request.group_name, 'left_arm');
  assert.equal(goal.request.workspace_parameters.header.frame_id, 'openarm_left_base_link');
  assert.deepEqual(goal.request.workspace_parameters.min_corner, { x: -1, y: -1, z: -1 });
  assert.deepEqual(goal.request.workspace_parameters.max_corner, { x: 1, y: 1, z: 1 });

  const constraints = goal.request.goal_constraints[0];
  const positionConstraint = constraints.position_constraints[0];
  assert.equal(positionConstraint.link_name, 'openarm_left_ee_base_link');
  assert.equal(positionConstraint.header.frame_id, 'openarm_left_base_link');
  assert.deepEqual(
    positionConstraint.constraint_region.primitives[0].dimensions,
    [0.001],
    'допуск позиции 0.001',
  );
  assert.deepEqual(positionConstraint.constraint_region.primitive_poses[0].position, {
    x: 0.36,
    y: 0.05,
    z: -0.25,
  });

  const orientationConstraint = constraints.orientation_constraints[0];
  assert.deepEqual(orientationConstraint.orientation, { x: 0, y: 0, z: 0, w: 1 });
  assert.equal(orientationConstraint.absolute_x_axis_tolerance, 0.01);
  assert.equal(orientationConstraint.absolute_y_axis_tolerance, 0.01);
  assert.equal(orientationConstraint.absolute_z_axis_tolerance, 0.01);

  assert.deepEqual(goal.request.start_state.joint_state.name, JOINT_STATE.name);
  assert.deepEqual(goal.request.start_state.joint_state.position, JOINT_STATE.position);

  assert.equal(goal.request.num_planning_attempts, 5);
  assert.equal(goal.request.allowed_planning_time, 5.0);
  assert.equal(goal.request.max_velocity_scaling_factor, 0.5);
  assert.equal(goal.request.max_acceleration_scaling_factor, 0.5);
  assert.equal(goal.planning_options.plan_only, false, 'цель сразу выполняется');

  assert.deepEqual(robot.trace, ['moveTo coffeeMachine']);
  await robot.destroy();
});

test('moveTo: NO_IK_SOLUTION → UNREACHABLE', async () => {
  const { robot } = await createRobotWith({ result: { error_code: { val: -31 } } });
  await assert.rejects(
    () => robot.moveTo(POSITIONS.coffeeMachine),
    (err) => err.code === 'UNREACHABLE',
  );
  await robot.destroy();
});

test('moveTo: COLLISION → COLLISION', async () => {
  const { robot } = await createRobotWith({ result: { error_code: { val: -11 } } });
  await assert.rejects(
    () => robot.moveTo(POSITIONS.coffeeMachine),
    (err) => err.code === 'COLLISION',
  );
  await robot.destroy();
});

test('moveTo: таймаут → отмена цели и TIMEOUT', async () => {
  const { robot, state } = await createRobotWith(
    {
      sendGoal: (st) => ({
        isAccepted: () => true,
        getResult: () => new Promise(() => {}),
        cancelGoal: async () => { st.cancels += 1; },
        isSucceeded: () => false,
      }),
    },
    { moveTimeoutMs: 30 },
  );
  await assert.rejects(
    () => robot.moveTo(POSITIONS.coffeeMachine),
    (err) => err.code === 'TIMEOUT',
  );
  assert.equal(state.cancels, 1, 'цель отменена при таймауте');
  await robot.destroy();
});

test('moveTo: цель отклонена action-сервером → HARDWARE', async () => {
  const { robot } = await createRobotWith({ acceptGoal: false });
  await assert.rejects(
    () => robot.moveTo(POSITIONS.coffeeMachine),
    (err) => err.code === 'HARDWARE',
  );
  await robot.destroy();
});

test('инициализация: action-сервер недоступен → NOT_READY и очистка', async () => {
  const fake = createFakeRcl({ serverAvailable: false });
  await assert.rejects(
    () => createMoveItRobot({ rclnodejs: fake.rclnodejs, config: FAST_CONFIG, log: false, ...TIMINGS }),
    (err) => err.code === 'NOT_READY',
  );
  assert.equal(fake.state.actionClientDestroyed, true);
  assert.equal(fake.state.subDestroyed, true);
  assert.equal(fake.state.stopped, true, 'node.stop() вызван');
  assert.equal(fake.state.nodeDestroyed, true);
  assert.equal(fake.state.shutdown, true, 'rclnodejs.shutdown() вызван');
});

test('инициализация: нет /joint_states → HARDWARE', async () => {
  const fake = createFakeRcl({ jointStateNever: true });
  await assert.rejects(
    () => createMoveItRobot({
      rclnodejs: fake.rclnodejs,
      config: FAST_CONFIG,
      log: false,
      ...TIMINGS,
      jointStateTimeoutMs: 30,
    }),
    (err) => err.code === 'HARDWARE',
  );
  assert.equal(fake.state.shutdown, true);
});

test('инициализация: rclnodejs не установлен → NOT_READY', async () => {
  await assert.rejects(
    () => createMoveItRobot({
      importRclnodejs: async () => {
        throw new Error("Cannot find module 'rclnodejs'");
      },
      config: FAST_CONFIG,
      log: false,
    }),
    (err) => err.code === 'NOT_READY' && /rclnodejs недоступен/.test(err.message),
  );
});

test('инициализация: сбой spin → HARDWARE и очистка', async () => {
  const fake = createFakeRcl({ spinThrows: true });
  await assert.rejects(
    () => createMoveItRobot({ rclnodejs: fake.rclnodejs, config: FAST_CONFIG, log: false, ...TIMINGS }),
    (err) => err.code === 'HARDWARE',
  );
  assert.equal(fake.state.shutdown, true);
});

test('home: использует позицию home из конфига', async () => {
  const { robot, state } = await createRobotWith();
  await robot.home();
  assert.equal(state.goals.length, 1);
  assert.deepEqual(
    state.goals[0].request.goal_constraints[0].position_constraints[0]
      .constraint_region.primitive_poses[0].position,
    { x: 0, y: 0.123, z: -0.436 },
  );
  assert.deepEqual(robot.trace, ['home']);
  await robot.destroy();
});

test('gripper и дозирование: трасса вызовов (мок-операции)', async () => {
  const { robot } = await createRobotWith({}, { gripperMs: 5 });
  await robot.closeGripper();
  await robot.openGripper();
  await robot.waitFor(0.04, 'volume_l');
  assert.deepEqual(robot.trace.map((t) => t.split(' ')[0]), ['closeGripper', 'openGripper', 'waitFor']);
  assert.match(robot.trace[2], /~40ms/, 'дозирование спит пропорционально объёму');
  await robot.destroy();
});

test('pressButton: ждёт actionMs("press_brew") из конфига', async () => {
  const { robot } = await createRobotWith(
    {},
    { config: { positions: POSITIONS, actions: { press_brew: 30 } } },
  );
  const started = Date.now();
  await robot.pressButton();
  assert.ok(Date.now() - started >= 25, 'pressButton ждёт длительность из конфига');
  assert.deepEqual(robot.trace, ['pressButton']);
  await robot.destroy();
});

test('destroy: отменяет активный goal и блокирует вызовы', async () => {
  const { robot, state } = await createRobotWith(
    {
      sendGoal: (st) => ({
        isAccepted: () => true,
        getResult: () => new Promise(() => {}),
        cancelGoal: async () => { st.cancels += 1; },
        isSucceeded: () => false,
      }),
    },
    { moveTimeoutMs: 5000 },
  );
  const pending = robot.moveTo(POSITIONS.coffeeMachine);
  await new Promise((resolve) => setTimeout(resolve, 10));
  assert.equal(state.goals.length, 1);

  await robot.destroy();
  await assert.rejects(() => pending, (err) => err.code === 'NOT_READY');
  assert.equal(state.cancels, 1);
  assert.equal(state.shutdown, true);

  await assert.rejects(() => robot.home(), (err) => err.code === 'NOT_READY');
});

test('createRobot(moveit): рабочий rclnodejs даёт moveit-робота', async () => {
  const { rclnodejs, state } = createFakeRcl();
  const robot = createRobot({
    mode: 'moveit',
    rclnodejs,
    config: FAST_CONFIG,
    log: false,
    ...TIMINGS,
  });
  assertRobotClient(robot);
  await robot.moveTo(POSITIONS.coffeeMachine);
  assert.equal(state.goals.length, 1);
  assert.deepEqual(robot.trace, ['moveTo coffeeMachine']);
  await robot.destroy();
});

test('createRobot(moveit): при недоступном ROS фолбэк на мок-робота', async () => {
  const robot = createRobot({
    mode: 'moveit',
    positions: POSITIONS,
    config: FAST_CONFIG,
    log: false,
    importRclnodejs: async () => {
      throw new Error("Cannot find module 'rclnodejs'");
    },
  });
  assertRobotClient(robot);
  await robot.moveTo(POSITIONS.coffeeMachine);
  await robot.pressButton();
  assert.deepEqual(robot.trace.map((t) => t.split(' ')[0]), ['moveTo', 'pressButton']);
});