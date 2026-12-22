// Тесты ROS-клиента (ops/ros_robot.mjs): команды публикуются в
// /barista/execute_order, статусы приходят из /barista/order_status.
// rclnodejs подменяется фейком, поэтому ROS для тестов не нужен.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createRosRobot } from '../ops/ros_robot.mjs';
import { assertRobotClient, createRobot } from '../ops/robot.mjs';

const POSITIONS = {
  home: { x: 0.0, y: 0.123, z: -0.436, qx: 0, qy: 0, qz: 0, qw: 1 },
  coffeeMachine: { x: 0.36, y: 0.05, z: -0.25, qx: 0, qy: 0, qz: 0, qw: 1 },
};
const FAST_CONFIG = { positions: POSITIONS, actions: { press_brew: 5 } };

function createFakeRcl(opts = {}) {
  const state = {
    inited: false,
    shutdown: false,
    nodeName: null,
    spun: false,
    stopped: false,
    nodeDestroyed: false,
    publisher: null,
    publisherDestroyed: false,
    subscription: null,
    subscriptionDestroyed: false,
    published: [],
    emitStatus: null,
  };

  class FakeString {
    constructor() {
      this.data = '';
    }
  }

  const node = {
    createPublisher(type, topic) {
      state.publisher = { type, topic };
      return {
        publish(msg) {
          state.published.push({ topic, msg });
          if (opts.onPublish) opts.onPublish(msg, state);
        },
        destroy() { state.publisherDestroyed = true; },
      };
    },
    createSubscription(type, topic, callback) {
      state.subscription = { type, topic };
      state.emitStatus = (data) => callback({
        data: typeof data === 'string' ? data : JSON.stringify(data),
      });
      return { destroy() { state.subscriptionDestroyed = true; } };
    },
    stop() { state.stopped = true; },
    destroy() { state.nodeDestroyed = true; },
  };

  const rclnodejs = {
    async init() { state.inited = true; },
    async shutdown() { state.shutdown = true; },
    createNode(name) {
      state.nodeName = name;
      return node;
    },
    require(name) {
      if (name === 'std_msgs/msg/String') return FakeString;
      throw new Error(`Неизвестный тип сообщения: ${name}`);
    },
    spin() {
      state.spun = true;
      if (opts.spinThrows) throw new Error('spin crashed');
    },
  };

  return { rclnodejs, state };
}

async function createRobotWith(rclOpts = {}, robotOpts = {}) {
  const fake = createFakeRcl(rclOpts);
  const robot = await createRosRobot({
    rclnodejs: fake.rclnodejs,
    config: FAST_CONFIG,
    log: false,
    ...robotOpts,
  });
  return { robot, state: fake.state };
}

function lastCommand(state) {
  assert.ok(state.published.length > 0, 'команда не опубликована');
  return JSON.parse(state.published[state.published.length - 1].msg.data);
}

async function waitForPublished(state, count = 1, timeoutMs = 200) {
  const deadline = Date.now() + timeoutMs;
  while (state.published.length < count && Date.now() < deadline) {
    await new Promise((resolve) => setTimeout(resolve, 1));
  }
  assert.equal(state.published.length, count, 'команда не опубликована');
}

test('инициализация: node, publisher, subscription, spin', async () => {
  const { robot, state } = await createRobotWith();
  assertRobotClient(robot);
  assert.ok(Array.isArray(robot.trace));
  assert.equal(state.inited, true);
  assert.equal(state.nodeName, 'barista_robot_client');
  assert.equal(state.spun, true);
  assert.equal(state.publisher.topic, '/barista/execute_order');
  assert.equal(state.subscription.topic, '/barista/order_status');
  await robot.destroy();
});

test('moveTo: публикует move_to и ждёт move_completed', async () => {
  const { robot, state } = await createRobotWith();
  const pending = robot.moveTo(POSITIONS.coffeeMachine);
  await waitForPublished(state);
  const command = lastCommand(state);

  assert.equal(command.action, 'move_to');
  assert.equal(command.params.x, 0.36);
  assert.equal(command.params.y, 0.05);
  assert.equal(command.params.z, -0.25);
  assert.equal(command.params.qw, 1);

  state.emitStatus({ id: command.id, status: 'move_completed' });
  await pending;
  assert.deepEqual(robot.trace, ['moveTo coffeeMachine']);
  await robot.destroy();
});

test('moveTo: move_failed → reject с кодом и сообщением', async () => {
  const { robot, state } = await createRobotWith();
  const pending = robot.moveTo(POSITIONS.coffeeMachine);
  await waitForPublished(state);
  const command = lastCommand(state);
  state.emitStatus({
    id: command.id,
    status: 'move_failed',
    code: 'UNREACHABLE',
    message: 'IK не нашёл решение',
  });

  await assert.rejects(
    () => pending,
    (err) => err.code === 'UNREACHABLE' && /IK/.test(err.message),
  );
  await robot.destroy();
});

test('gripper и кнопка: статусы closed/opened/pressed', async () => {
  const { robot, state } = await createRobotWith();
  const cases = [
    ['closeGripper', 'close_gripper', 'gripper_closed', 'closeGripper'],
    ['openGripper', 'open_gripper', 'gripper_opened', 'openGripper'],
    ['pressButton', 'press_button', 'button_pressed', 'pressButton'],
  ];

  for (const [method, action, status, traceEvent] of cases) {
    const pending = robot[method]();
    const command = lastCommand(state);
    assert.equal(command.action, action);
    state.emitStatus({ id: command.id, status });
    await pending;
    assert.ok(robot.trace.includes(traceEvent));
  }
  await robot.destroy();
});

test('waitFor: переводит объём в секунды и ждёт wait_completed', async () => {
  const { robot, state } = await createRobotWith();
  const pending = robot.waitFor(0.04, 'volume_l');
  const command = lastCommand(state);
  assert.equal(command.action, 'wait');
  assert.equal(command.params.seconds, 0.04);
  state.emitStatus({ id: command.id, status: 'wait_completed' });
  await pending;
  assert.match(robot.trace[0], /~40ms/);
  await robot.destroy();
});

test('home: публикует home и ждёт home_completed', async () => {
  const { robot, state } = await createRobotWith();
  const pending = robot.home();
  const command = lastCommand(state);
  assert.equal(command.action, 'home');
  state.emitStatus({ id: command.id, status: 'home_completed' });
  await pending;
  assert.deepEqual(robot.trace, ['home']);
  await robot.destroy();
});

test('error и unknown_command → reject', async () => {
  const { robot, state } = await createRobotWith();

  let pending = robot.pressButton();
  let command = lastCommand(state);
  state.emitStatus({
    id: command.id,
    status: 'unknown_command',
    message: 'Неизвестная команда: press_button',
  });
  await assert.rejects(() => pending, /Неизвестная команда/);

  pending = robot.pressButton();
  command = lastCommand(state);
  state.emitStatus({ id: command.id, status: 'error', message: 'сбой' });
  await assert.rejects(() => pending, (err) => /сбой/.test(err.message));
  await robot.destroy();
});

test('статус без id относится к самой старой команде', async () => {
  const { robot, state } = await createRobotWith();
  const pending = robot.openGripper();
  state.emitStatus({ status: 'gripper_opened' });
  await pending;
  await robot.destroy();
});

test('таймаут команды → TIMEOUT', async () => {
  const { robot } = await createRobotWith({}, { commandTimeoutMs: 20 });
  await assert.rejects(
    () => robot.pressButton(),
    (err) => err.code === 'TIMEOUT',
  );
  await robot.destroy();
});

test('destroy: отклоняет ожидающие команды и освобождает ROS', async () => {
  const { robot, state } = await createRobotWith({}, { commandTimeoutMs: 5000 });
  const pending = robot.pressButton();

  await robot.destroy();
  await assert.rejects(() => pending, (err) => err.code === 'NOT_READY');
  assert.equal(state.subscriptionDestroyed, true);
  assert.equal(state.publisherDestroyed, true);
  assert.equal(state.stopped, true);
  assert.equal(state.nodeDestroyed, true);
  assert.equal(state.shutdown, true);

  await assert.rejects(() => robot.home(), (err) => err.code === 'NOT_READY');
});

test('сбой spin → HARDWARE и очистка', async () => {
  const fake = createFakeRcl({ spinThrows: true });
  await assert.rejects(
    () => createRosRobot({
      rclnodejs: fake.rclnodejs,
      config: FAST_CONFIG,
      log: false,
    }),
    (err) => err.code === 'HARDWARE',
  );
  assert.equal(fake.state.shutdown, true);
});

test('rclnodejs не установлен → NOT_READY', async () => {
  await assert.rejects(
    () => createRosRobot({
      importRclnodejs: async () => {
        throw new Error("Cannot find module 'rclnodejs'");
      },
      config: FAST_CONFIG,
      log: false,
    }),
    (err) => err.code === 'NOT_READY' && /rclnodejs недоступен/.test(err.message),
  );
});

test('createRobot(moveit): фейковый rclnodejs даёт ROS-клиента', async () => {
  const { rclnodejs, state } = createFakeRcl();
  const robot = createRobot({
    mode: 'moveit',
    rclnodejs,
    config: FAST_CONFIG,
    log: false,
  });
  assertRobotClient(robot);

  const pending = robot.pressButton();
  await waitForPublished(state);
  const command = lastCommand(state);
  state.emitStatus({ id: command.id, status: 'button_pressed' });
  await pending;

  assert.deepEqual(robot.trace, ['pressButton']);
  await robot.destroy();
});
