// Реестр операций плана: имя операции → что она делает с роботом.
// Используется и диспатчером (executeOp), и резолвером планов — чтобы шаблон
// с опечаткой в имени операции падал при генерации плана, а не на середине
// приготовления.

import { readPositionsConfig } from './mock_robot.mjs';

export const OPS = {
  // Взять стакан. Пока идёт через moveTo + closeGripper: реальный pick
  // (robot.pick) доступен клиенту, но переключение операции на него меняет
  // трассы в test/ops.test.mjs — см. app/docs/py/kiosk-robot-bridge.md.
  place_cup: {
    label: 'Взять стакан',
    run: async (robot, params, positions) => {
      await robot.moveTo(positions.cupDispenser);
      await robot.closeGripper();
    },
  },
  brew: {
    label: 'Сварить эспрессо',
    run: async (robot, params, positions) => {
      await robot.moveTo(positions.coffeeMachine);
      // Один шот — 36 г за 25 секунд; второй шот просто выливается, если нужен один.
      const shots = Math.max(1, Math.round(params.shots ?? 1));
      for (let i = 0; i < shots; i += 1) {
        await robot.pressButton();
        await robot.waitFor(params.volume_l ?? 0, 'volume_l');
      }
    },
  },
  steam_milk: {
    label: 'Взбить молоко',
    run: async (robot, params, positions) => {
      await robot.moveTo(positions.milkSteamer);
      await robot.waitFor(params.volume_l ?? 0, 'volume_l');
    },
  },
  pour_syrup: {
    label: 'Добавить сироп',
    run: async (robot, params, positions) => {
      await robot.moveTo(positions.syrupDispenser);
      await robot.waitFor(params.volume_l ?? 0, 'volume_l');
    },
  },
  // Выдача: поставить стакан на лоток и отпустить. Аналогично place_cup —
  // пока moveTo + openGripper, а не robot.place().
  serve: {
    label: 'Выдать напиток',
    run: async (robot, params, positions) => {
      await robot.moveTo(positions.servingTray);
      await robot.openGripper();
    },
  },
  home: {
    label: 'Вернуться в исходное положение',
    run: async (robot, params, positions) => {
      await robot.home();
    },
  },
};

export const OP_NAMES = Object.keys(OPS);

export function isKnownOp(op) {
  return Object.hasOwn(OPS, op);
}

// Выполнить одну операцию плана. positions — точки из config/positions.json;
// если они не переданы, читаются с диска (см. DEFAULT_POSITIONS в mock_robot).
//
// Точка «home» в конфиге — позиция кисти, а не углы суставов, поэтому home
// вызывается напрямую у робота: движение по суставной цели надёжнее IK-цели.
export async function executeOp(op, robot, params = {}, positions = null) {
  if (!isKnownOp(op)) throw new Error(`Неизвестная операция: ${op}`);
  const target = positions ?? (await readPositionsConfig()).positions ?? {};
  await OPS[op].run(robot, params ?? {}, target);
}
