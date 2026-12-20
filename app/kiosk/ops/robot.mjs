// Абстракция робота: интерфейс RobotClient и фабрика его реализаций.
// Оркестратор и диспатчер операций работают только с этим интерфейсом, поэтому
// замена мока на реальный MoveIt/OpenArm не затрагивает логику планов.
//
// Позиция — { x, y, z, qx, qy, qz, qw } в системе координат базы руки
// (см. config/positions.json).

import { createMockRobot } from './mock_robot.mjs';

export const ROBOT_MODES = ['mock', 'moveit'];

/**
 * Выбрать реализацию робота.
 * @param {{ mode?: string, positions?: object }} options mode по умолчанию — из
 *        переменной окружения ROBOT, иначе "mock".
 */
export function createRobot(options = {}) {
  const mode = options.mode ?? process.env.ROBOT ?? 'mock';
  if (mode === 'mock') return createMockRobot(options.positions);
  if (mode === 'moveit') {
    // Реальный MoveIt-клиент (rclnodejs, move_action) появится отдельной
    // итерацией: он тянет ROS-зависимости и не может запускаться в CI.
    throw new Error('Режим moveit не реализован: используй ROBOT=mock');
  }
  throw new Error(`Неизвестный режим робота: ${mode}`);
}

/**
 * Проверка, что объект удовлетворяет контракту RobotClient.
 * Используется в тестах, чтобы мок не разъезжался с интерфейсом.
 */
export function assertRobotClient(robot) {
  const methods = ['moveTo', 'closeGripper', 'openGripper', 'pressButton', 'waitFor', 'home'];
  for (const name of methods) {
    if (typeof robot?.[name] !== 'function') {
      throw new Error(`RobotClient: отсутствует метод ${name}()`);
    }
  }
  return robot;
}
