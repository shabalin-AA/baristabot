// Оркестратор: принимает заказы, резервирует ингредиенты, проигрывает
// сценарий приготовления (таймеры-моки) и отдаёт заказы на выдачу.
// Выдача подтверждается отдельно (POST /orders/:number/pickup) — позже её
// заменит физический датчик.

import { promises as fs } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { getDrinks, listIngredients, readIngredient, readRecipe, writeIngredient, withStoreLock } from './store.mjs';
import { broadcast } from './sse.mjs';

const ROOT = path.dirname(fileURLToPath(import.meta.url));
const ORDERS_LOG = path.join(ROOT, 'orders.log');

const STUCK_TIMEOUT_MS = 2 * 60 * 1000; // заказ «завис», если нет прогресса 2 минуты
const STEP_DURATION_MS = 3000; // длительность одного шага приготовления (мок)

// История заказов в orders.log: final-статусы (ready/failed/handed_over) для отладки.
function logOrder(event, order) {
  const entry = JSON.stringify({
    time: new Date().toISOString(),
    event,
    number: order.number,
    status: order.status,
    items: order.items.map((i) => `${i.qty}x ${i.drinkId}`),
    ...(order.failReason ? { failReason: order.failReason } : {}),
  });
  fs.appendFile(ORDERS_LOG, entry + '\n', 'utf8').catch((err) => console.error('orders.log:', err));
}

// Сценарий приготовления по ингредиентам напитка.
function buildSteps(recipe) {
  const steps = ['Стаканчик в держатель', 'Приготовление эспрессо'];
  const ing = recipe.ingredients ?? {};
  if (ing.milk > 0) steps.push('Взбивание молока');
  steps.push('Промывка группы');
  return steps; // «Выдача» — отдельная фаза, подтверждается датчиком/API
}

export function createOrchestrator() {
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
      createdAt: order.createdAt,
    };
  }

  async function returnIngredients(order) {
    for (const [ingId, amount] of Object.entries(order.reserved)) {
      const current = await readIngredient(ingId).catch(() => 0);
      await writeIngredient(ingId, current + amount);
    }
  }

  async function failOrder(order, reason) {
    if (order.status !== 'cooking') return;
    order.status = 'failed';
    order.failReason = reason;
    await returnIngredients(order);
    logOrder('failed', order);
    broadcast('order_failed', publicOrder(order));
    broadcast('drinks_updated', null);
  }

  async function completeOrder(order) {
    if (order.status !== 'cooking') return;
    order.status = 'ready';
    order.readyAt = Date.now();
    logOrder('ready', order);
    broadcast('order_ready', publicOrder(order));
    setTimeout(() => orders.delete(order.number), 60 * 1000);
  }

  async function cook(order) {
    try {
      for (let i = 0; i < order.steps.length; i += 1) {
        if (order.status !== 'cooking') return;
        order.step = i + 1;
        order.lastUpdate = Date.now();
        broadcast('order_updated', publicOrder(order));
        await new Promise((resolve) => setTimeout(resolve, STEP_DURATION_MS));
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
      return withStoreLock(async () => {
        const number = nextNumber;
        nextNumber += 1;

        const orderItems = [];
        const reserved = {}; // ingId -> суммарное количество
        for (const item of items) {
          const [drinks, recipe] = await Promise.all([getDrinks(), readRecipe(item.drinkId)]);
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
          orderItems.push({ drinkId: item.drinkId, drinkName: recipe.name ?? item.drinkId, qty });
        }

        // Проверяем нехватку по суммарному резерву, затем списываем одним проходом.
        const ingredientsList = await listIngredients();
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
          const current = await readIngredient(ingId);
          await writeIngredient(ingId, current - amount);
        }

        // Сценарий общий для всего заказа: шаг «взбивание молока», если в нём есть молоко.
        let hasMilk = false;
        for (const item of orderItems) {
          const recipe = await readRecipe(item.drinkId);
          if ((recipe.ingredients ?? {}).milk > 0) hasMilk = true;
        }
        const order = {
          number,
          items: orderItems,
          status: 'cooking',
          steps: buildSteps({ ingredients: { milk: hasMilk ? 1 : 0 } }),
          step: 0,
          reserved,
          lastUpdate: Date.now(),
          createdAt: Date.now(),
        };
        order.totalSteps = order.steps.length;
        orders.set(number, order);

        broadcast('drinks_updated', null);
        broadcast('order_created', publicOrder(order));
        cook(order); // намеренно без await: сценарий идёт в фоне, ошибки ловятся внутри
        return publicOrder(order);
      });
    },

    listOrders() {
      return [...orders.values()]
        .filter((o) => o.status !== 'ready' || Date.now() - o.readyAt < 60 * 1000)
        .map(publicOrder);
    },

    // Выдача: клиент показал чек, оператор/датчик подтверждает выдачу заказа.
    async pickupOrder(number) {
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
      order.status = 'handed_over';
      order.handedOverAt = Date.now();
      logOrder('handed_over', order);
      broadcast('order_handed_over', publicOrder(order));
      setTimeout(() => orders.delete(number), 30 * 1000);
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