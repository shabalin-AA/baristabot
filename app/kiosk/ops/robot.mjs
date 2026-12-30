// Абстракция робота: интерфейс RobotClient и фабрика его реализаций.
// Оркестратор и диспатчер операций работают только с этим интерфейсом, поэтому
// замена мока на реальный MoveIt/OpenArm не затрагивает логику планов.
//
// Позиция — { x, y, z, qx, qy, qz, qw } в системе координат базы руки
// (см. config/positions.json).

import { createMockRobot } from './mock_robot.mjs';
import { createRosRobot } from './ros_robot.mjs';

export const ROBOT_MODES = ['mock', 'moveit'];

// ROS-клиент инициализируется асинхронно (rclnodejs.init, создание node).
// createRobot остаётся синхронным для оркестратора, поэтому возвращаем ленивый
// фасад: первый вызов метода дожидается инициализации, а при её ошибке
// переключается на мок-робота, чтобы киоск продолжил работать.
function createLazyMoveItRobot(options) {
  let instance = null;
  let pending = null;
  const localTrace = [];
  const methods = [
    'moveTo', 'closeGripper', 'openGripper', 'pressButton', 'waitFor', 'home',
    'pick', 'place', 'release',
  ];

  const getInstance = () => {
    if (!pending) {
      pending = Promise.resolve()
        .then(() => createRosRobot({ ...options, trace: localTrace }))
        .then((robot) => {
          instance = robot;
          return robot;
        })
        .catch((err) => {
          if (options.log !== false) {
            console.error(`ROS-робот недоступен (${err?.code ?? 'ERROR'}: ${err?.message ?? err}), фолбэк на мок-робота`);
          }
          const mock = createMockRobot({
            positions: options.positions,
            log: options.log,
            config: options.config,
          });
          instance = mock;
          return mock;
        });
    }
    return pending;
  };

  return new Proxy({}, {
    get(_target, prop) {
      if (prop === 'trace') return instance?.trace ?? localTrace;
      if (prop === 'ready') return getInstance();
      if (prop === 'destroy') {
        return async () => {
          if (!pending) return;
          const robot = await getInstance();
          await robot.destroy?.();
        };
      }
      if (typeof prop === 'string' && methods.includes(prop)) {
        return async (...args) => {
          const robot = await getInstance();
          return robot[prop](...args);
        };
      }
      return undefined;
    },
  });
}

/**
 * Выбрать реализацию робота.
 * @param {{ mode?: string, positions?: object }} options mode по умолчанию — из
 *        переменной окружения ROBOT, иначе "mock".
 */
export function createRobot(options = {}) {
  const mode = options.mode ?? process.env.ROBOT ?? 'mock';
  if (mode === 'mock') return createMockRobot(options.positions);
  if (mode === 'moveit') return createLazyMoveItRobot(options);
  throw new Error(`Неизвестный режим робота: ${mode}`);
}

/**
 * Проверка, что объект удовлетворяет контракту RobotClient.
 * Используется в тестах, чтобы мок не разъезжался с интерфейсом.
 */
export function assertRobotClient(robot) {
  const methods = [
    'moveTo', 'closeGripper', 'openGripper', 'pressButton', 'waitFor', 'home',
    'pick', 'place', 'release',
  ];
  for (const name of methods) {
    if (typeof robot?.[name] !== 'function') {
      throw new Error(`RobotClient: отсутствует метод ${name}()`);
    }
  }
  return robot;
}
