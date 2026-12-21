// Тесты робота и диспатчера операций: контракт RobotClient, вызовы мок-робота
// и маппинг операций из ops/registry.mjs.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { assertRobotClient, createRobot } from '../ops/robot.mjs';
import { createMockRobot } from '../ops/mock_robot.mjs';
import { executeOp, isKnownOp, OP_NAMES } from '../ops/registry.mjs';
import { withRobotLock, resetRobotQueue } from '../ops/queue.mjs';

// Позиции и таймауты подставные: тесты не должны ждать реальные движения.
const POSITIONS = {
  home: { x: 0, y: 0.123, z: -0.436, durationMs: 1 },
  cupDispenser: { x: 0.32, y: 0.18, z: -0.28, durationMs: 1 },
  coffeeMachine: { x: 0.36, y: 0.05, z: -0.25, durationMs: 1 },
  milkSteamer: { x: 0.34, y: 0.22, z: -0.22, durationMs: 1 },
  syrupDispenser: { x: 0.3, y: -0.1, z: -0.26, durationMs: 1 },
  servingTray: { x: 0.38, y: -0.18, z: -0.3, durationMs: 1 },
};

// Тестовый конфиг: подменяет config/positions.json, чтобы мок спал доли миллисекунды.
const FAST_CONFIG = {
  positions: POSITIONS,
  actions: { press_brew: 1, steam_milk: 1, pour_syrup: 1, add_topping: 1 },
};

test('createRobot: по умолчанию мок', () => {
  const robot = createRobot({ positions: POSITIONS });
  assertRobotClient(robot);
  assert.equal(typeof robot.trace, 'object');
});

test('createRobot: неизвестный режим — ошибка конфигурации', () => {
  assert.throws(() => createRobot({ mode: 'nope' }), /Неизвестный режим робота: nope/);
});

test('createRobot: режим moveit без ROS фолбэчит на мок-робота', async () => {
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
  assert.deepEqual(robot.trace, ['moveTo coffeeMachine']);
});

test('mock_robot: мок удовлетворяет контракту и пишет трассу вызовов', async () => {
  const robot = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await robot.moveTo(POSITIONS.coffeeMachine);
  await robot.pressButton();
  await robot.waitFor(0.04, 'volume_l');
  await robot.home();
  assert.deepEqual(robot.trace.map((t) => t.split(' ')[0]), ['moveTo', 'pressButton', 'waitFor', 'home']);
});

test('executeOp: place_cup берёт стакан и закрывает gripper', async () => {
  const robot = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await executeOp('place_cup', robot, { count: 1 }, POSITIONS);
  assert.deepEqual(robot.trace, ['moveTo cupDispenser', 'closeGripper']);
});

test('executeOp: brew варит нужное число шотов', async () => {
  const robot = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await executeOp('brew', robot, { shots: 2, volume_l: 0.04 }, POSITIONS);
  assert.deepEqual(robot.trace.map((t) => t.split(' ')[0]), ['moveTo', 'pressButton', 'waitFor', 'pressButton', 'waitFor']);
});

test('executeOp: steam_milk и pour_syrup идут к своим источникам', async () => {
  const milk = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await executeOp('steam_milk', milk, { volume_l: 0.15 }, POSITIONS);
  assert.equal(milk.trace[0], 'moveTo milkSteamer');

  const syrup = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await executeOp('pour_syrup', syrup, { volume_l: 0.02 }, POSITIONS);
  assert.equal(syrup.trace[0], 'moveTo syrupDispenser');
});

test('executeOp: serve ставит стакан на лоток и открывает gripper', async () => {
  const robot = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await executeOp('serve', robot, {}, POSITIONS);
  assert.deepEqual(robot.trace, ['moveTo servingTray', 'openGripper']);
});

test('executeOp: home возвращает руку', async () => {
  const robot = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await executeOp('home', robot, {}, POSITIONS);
  assert.deepEqual(robot.trace, ['home']);
});

test('executeOp: неизвестная операция — ошибка', async () => {
  const robot = createMockRobot({ positions: POSITIONS, log: false, config: FAST_CONFIG });
  await assert.rejects(() => executeOp('fly', robot, {}, POSITIONS), /Неизвестная операция: fly/);
});

test('реестр операций покрывает контракт из спецификации', () => {
  for (const op of ['place_cup', 'brew', 'steam_milk', 'pour_syrup', 'serve', 'home']) {
    assert.ok(isKnownOp(op), `нет операции ${op}`);
    assert.ok(OP_NAMES.includes(op));
  }
});

test('очередь робота: заказы не пересекаются по времени', async () => {
  resetRobotQueue();
  const active = { count: 0, max: 0 };
  const run = (id) => withRobotLock(async () => {
    active.count += 1;
    active.max = Math.max(active.max, active.count);
    await new Promise((resolve) => setTimeout(resolve, 20));
    active.count -= 1;
    return id;
  });
  const results = await Promise.all([run(1), run(2), run(3)]);
  assert.deepEqual(results, [1, 2, 3], 'порядок постановки в очередь сохранён');
  assert.equal(active.max, 1, 'одновременно руку двигает только один заказ');
});
