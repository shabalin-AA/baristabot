// Оркестратор: принимает заказы, резервирует ингредиенты и исполняет план
// движений робота. План строится шаблоном напитка (plan_resolver.mjs), операции
// выполняются диспатчером ops/registry.mjs. Выдача подтверждается отдельно
// (POST /orders/:number/serve) — позже её заменит физический датчик.

import { promises as fs } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  getDrinks,
  listIngredients,
  readIngredient,
  readRecipe,
  writeIngredient,
  withStoreLock,
} from './store.mjs';
import { broadcast } from './sse.mjs';
import { buildOrderPlan, resolvePlan } from './plan_resolver.mjs';
import { executeOp } from './ops/registry.mjs';
import { createRobot } from './ops/robot.mjs';
import { withRobotLock } from './ops/queue.mjs';

const ROOT = path.dirname(fileURLToPath(import.meta.url));
const ORDERS_LOG = path.join(ROOT, 'orders.log');

const STUCK_TIMEOUT_MS = 2 * 60 * 1000; // заказ «завис», если нет прогресса 2 минуты

// История заказов в orders.log: final-статусы (ready/failed/served) для отладки.
async function logOrder(event, order) {
  const entry = JSON.stringify({
    time: new Date().toISOString(),
    event,
    number: order.number,
    status: order.status,
    items: order.items.map((i) => `${i.qty}x ${i.drinkId}`),
    ...(order.failReason ? { failReason: order.failReason } : {}),
  });
  await fs.appendFile(ORDERS_LOG, entry + '\n', 'utf8').catch((err) => console.error('orders.log:', err));
}

/**
 * @param {object} [deps] зависимости подставляются в тестах:
 *        robot — клиент робота (по умолчанию createRobot(), режим ROBOT),
 *        dispatch — вызов операции плана,
 *        lock — очередь доступа к роботу,
 *        logOrder — запись в orders.log (в тестах пишется в temp-файл).
 */
export function createOrchestrator(deps = {}) {
  // Робот создаётся лениво: тестам, которые подставляют свой dispatch, он не нужен.
  let robotInstance = null;
  const getRobot = () => (robotInstance ??= deps.robot ?? createRobot());
  const robot = new Proxy({}, {
    get(_target, prop) {
      return getRobot()[prop];
    },
  });
  // Прямой вызов операций — точка для тестов; по умолчанию идёт реестр.
  const dispatch = deps.dispatch ?? ((op) => executeOp(op.op, robot, op.params));
  // Очередь робота: два заказа не должны одновременно двигать одну руку.
  const lock = deps.lock ?? withRobotLock;
  const appendLog = deps.logOrder ?? logOrder;
  // Склад и рассылка событий тоже подставляются: тесты не должны списывать
  // реальные остатки и писать в orders.log.
  const storage = deps.store ?? { readIngredient, writeIngredient, listIngredients, getDrinks, readRecipe, withStoreLock };
  const emit = deps.broadcast ?? broadcast;
  /** @type {Map<number, object>} номер -> заказ */
  const orders = new Map();
  let nextNumber = 1;

  function publicOrder(order) {
    return {
      number: order.number,
      items: order.items.map((i) => ({ drinkId: i.drinkId, drinkName: i.drinkName, qty: i.qty })),
      status: order.status,
      step: order.step,
      totalSteps: order.totalSteps,
      currentAction: order.currentAction ?? null,
      createdAt: order.createdAt,
    };
  }

  async function returnIngredients(order) {
    for (const [ingId, amount] of Object.entries(order.reserved)) {
      const current = await storage.readIngredient(ingId).catch(() => 0);
      await storage.writeIngredient(ingId, current + amount);
    }
  }

  async function failOrder(order, reason) {
    if (order.status !== 'cooking') return;
    order.status = 'failed';
    order.failReason = reason;
    await returnIngredients(order);
    await appendLog('failed', order);
    emit('order_failed', publicOrder(order));
    emit('drinks_updated', null);
  }

  async function completeOrder(order) {
    if (order.status !== 'cooking') return;
    order.status = 'ready';
    order.readyAt = Date.now();
    order.currentAction = null;
    await appendLog('ready', order);
    emit('order_ready', publicOrder(order));
    // unref: таймер очистки не держит процесс живым (важно для тестов и выхода).
    setTimeout(() => orders.delete(order.number), 60 * 1000).unref();
  }

  async function cook(order) {
    try {
      for (let i = 0; i < order.plan.length; i += 1) {
        if (order.status !== 'cooking') return;
        const operation = order.plan[i];
        order.step = i + 1;
        order.currentAction = operation.label;
        order.lastUpdate = Date.now();
        emit('order_updated', publicOrder(order));
        // Причина ошибки содержит имя операции: на табло видно, где встало.
        await dispatch(operation);
        order.lastUpdate = Date.now();
      }
      if (order.status !== 'cooking') return;
      await completeOrder(order);
    } catch (err) {
      // Иначе заказ останется в статусе cooking до срабатывания watchdog.
      console.error(`Заказ #${order.number}: ошибка приготовления`, err);
      await failOrder(order, `Ошибка приготовления: ${err.message}`);
    }
  }

  return {
    async createOrder(items) {
      // items: [{ drinkId, qty }] — позиции заказа с количеством.
      // Вся проверка остатков и списание — под блокировкой склада (очередь),
      // чтобы параллельные запросы не резервировали одни и те же ингредиенты.
      return storage.withStoreLock(async () => {
        const number = nextNumber;
        nextNumber += 1;

        const orderItems = [];
        const reserved = {}; // ingId -> суммарное количество
        const drinkPlans = []; // план на каждый напиток (повторяется по qty)
        for (const item of items) {
          const [drinks, recipe] = await Promise.all([storage.getDrinks(), storage.readRecipe(item.drinkId)]);
          const drink = drinks.find((d) => d.id === item.drinkId);
          if (!drink) {
            const error = new Error(`Напиток не найден: ${item.drinkId}`);
            error.code = 404;
            throw error;
          }
          const qty = Math.max(1, Math.floor(item.qty));
          for (const [ingId, amount] of Object.entries(recipe.ingredients ?? {})) {
            reserved[ingId] = (reserved[ingId] ?? 0) + amount * qty;
          }
          drinkPlans.push({ ops: await resolvePlan(recipe), qty });
          orderItems.push({ drinkId: item.drinkId, drinkName: recipe.name ?? item.drinkId, qty });
        }

        // Проверяем нехватку по суммарному резерву, затем списываем одним проходом.
        const ingredientsList = await storage.listIngredients();
        const stock = new Map(ingredientsList.map((i) => [i.id, i.amount]));
        const missing = [];
        for (const [ingId, needed] of Object.entries(reserved)) {
          const rest = stock.get(ingId);
          if (rest === undefined || rest < needed) {
            missing.push({ id: ingId, needed, rest: rest ?? 0 });
          }
        }
        if (missing.length > 0) {
          const error = new Error('Недостаточно ингредиентов');
          error.code = 409;
          error.details = missing;
          throw error;
        }
        for (const [ingId, amount] of Object.entries(reserved)) {
          const current = await storage.readIngredient(ingId);
          await storage.writeIngredient(ingId, current - amount);
        }

        const plan = buildOrderPlan(drinkPlans);
        const order = {
          number,
          items: orderItems,
          status: 'cooking',
          plan,
          step: 0,
          reserved,
          lastUpdate: Date.now(),
          createdAt: Date.now(),
        };
        order.totalSteps = plan.length;
        orders.set(number, order);

        emit('drinks_updated', null);
        emit('order_created', publicOrder(order));
        // Намеренно без await: план идёт в фоне, ошибки ловятся внутри cook().
        lock(() => cook(order)).catch((err) => {
          console.error(`Заказ #${order.number}: сбой в очереди робота`, err);
        });
        return publicOrder(order);
      });
    },

    listOrders() {
      return [...orders.values()]
        .filter((o) => o.status !== 'ready' || Date.now() - o.readyAt < 60 * 1000)
        .map(publicOrder);
    },

    // Выдача: клиент показал чек, оператор/датчик подтверждает, что напиток забран.
    async serveOrder(number) {
      const order = orders.get(number);
      if (!order) {
        const error = new Error('Заказ не найден');
        error.code = 404;
        throw error;
      }
      if (order.status !== 'ready') {
        const error = new Error(`Заказ ещё не готов (статус: ${order.status})`);
        error.code = 409;
        throw error;
      }
      order.status = 'served';
      order.servedAt = Date.now();
      await appendLog('served', order);
      emit('order_served', publicOrder(order));
      setTimeout(() => orders.delete(number), 30 * 1000).unref();
      return publicOrder(order);
    },

    // Watchdog: заказ без прогресса дольше STUCK_TIMEOUT_MS переводим в failed
    // и возвращаем ингредиенты на склад.
    checkStuck() {
      const now = Date.now();
      for (const order of orders.values()) {
        if (order.status === 'cooking' && now - order.lastUpdate > STUCK_TIMEOUT_MS) {
          failOrder(order, 'Тайм-аут приготовления');
        }
      }
    },
  };
}
