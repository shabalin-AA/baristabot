// Мок-робот: имитирует движения таймерами из config/positions.json.
// Нужен, чтобы контракты оркестратора и SSE можно было проверять без ROS,
// и чтобы в логах было видно фактическую последовательность вызовов.

import { promises as fs } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.dirname(path.dirname(fileURLToPath(import.meta.url)));
const POSITIONS_CONFIG = path.join(ROOT, 'config', 'positions.json');

export const DEFAULT_POSITIONS = {
  home: { x: 0.0, y: 0.123, z: -0.436 },
  cupDispenser: { x: 0.32, y: 0.18, z: -0.28 },
  coffeeMachine: { x: 0.36, y: 0.05, z: -0.25 },
  milkSteamer: { x: 0.34, y: 0.22, z: -0.22 },
  syrupDispenser: { x: 0.30, y: -0.10, z: -0.26 },
  servingTray: { x: 0.38, y: -0.18, z: -0.30 },
};

// Длительности движений и дозирований читаются с диска: подстройка темпа
// без перезапуска процесса. Неверный/отсутствующий конфиг → значения по умолчанию.
export async function readPositionsConfig() {
  try {
    const raw = await fs.readFile(POSITIONS_CONFIG, 'utf8');
    return JSON.parse(raw);
  } catch (err) {
    if (err.code !== 'ENOENT') console.error('config/positions.json:', err.message);
    return { positions: {}, actions: {} };
  }
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

/**
 * @param {object} [options.positions] готовые позиции (для тестов)
 * @param {boolean} [options.log] печатать вызовы в консоль (по умолчанию true)
 * @param {object} [options.config] таймауты { positions: {…durationMs}, actions: {…} };
 *        по умолчанию читаются из config/positions.json
 */
export function createMockRobot(options = {}) {
  const positions = options.positions ?? DEFAULT_POSITIONS;
  const log = options.log ?? true;
  const trace = []; // журнал вызовов — используется тестами

  let config = { positions: {}, actions: {} };
  const moveMs = (name) => config.positions[name]?.durationMs ?? 200;
  const actionMs = (name) => config.actions[name] ?? 100;

  // Конфиг подгружается лениво и один раз: мок не должен требовать await при создании.
  let configReady = null;
  async function loadConfig() {
    if (configReady === null) {
      const source = options.config ?? readPositionsConfig();
      configReady = Promise.resolve(source).then((cfg) => {
        config = cfg;
      });
    }
    return configReady;
  }

  function record(event) {
    trace.push(event);
    if (log) console.log(`[mock_robot] ${event}`);
  }

  return {
    trace,

    async moveTo(position) {
      await loadConfig();
      const name = Object.keys(positions).find((k) => positions[k] === position);
      record(`moveTo ${name ?? JSON.stringify(position)}`);
      await sleep(moveMs(name ?? 'moveTo'));
    },

    async closeGripper() {
      await loadConfig();
      record('closeGripper');
      await sleep(100);
    },

    async openGripper() {
      await loadConfig();
      record('openGripper');
      await sleep(100);
    },

    async pressButton() {
      await loadConfig();
      record('pressButton');
      await sleep(actionMs('press_brew'));
    },

    // Захват/постановка: в мок-режиме имитируются длительным сном. Реальная
    // геометрия (веер кандидатов, IK, planning scene) живёт в app/robot.
    async pick(options = {}) {
      await loadConfig();
      const objectId = options.objectId ?? 'cup';
      record(`pick ${objectId}${options.graspMode ? ` (${options.graspMode})` : ''}`);
      await sleep(actionMs('pick'));
    },

    async place(options = {}) {
      await loadConfig();
      const name = Object.keys(positions).find((k) => positions[k] === options.target);
      record(`place ${name ?? JSON.stringify(options.target ?? {})}`);
      await sleep(actionMs('place'));
    },

    async release(objectId) {
      await loadConfig();
      record(`release ${objectId ?? '(последний)'}`);
      await sleep(100);
    },

    // Дозирование: мок спит пропорционально объёму в литрах (1 л ≈ 1000 мс,
    // т.е. 40 мл ≈ 40 мс), но не дольше разумного.
    async waitFor(amount, unit = 'volume_l') {
      await loadConfig();
      const perMs = unit === 'volume_l' ? 1000 : 10;
      const ms = Math.min(5000, Math.round((amount ?? 0) * perMs));
      record(`waitFor ${amount} ${unit} (~${ms}ms)`);
      await sleep(Math.max(0, ms));
    },

    async home() {
      await loadConfig();
      record('home');
      await sleep(moveMs('home'));
    },
  };
}
