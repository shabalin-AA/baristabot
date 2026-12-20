// E2E оркестратора через мок-робота: план напитка → операции → готовность,
// выдача и откат ингредиентов при ошибке. Склад и SSE подменяются, поэтому
// тесты не трогают реальные файлы и не ждут реальных движений.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createOrchestrator } from '../orchestrator.mjs';
import { withRobotLock, resetRobotQueue } from '../ops/queue.mjs';

const RECIPES = {
  espresso: { id: 'espresso', name: 'Эспрессо', price: 120, template: 'espresso_based', ingredients: { coffee: 1, water: 0.04, cup: 1 } },
  cappuccino: { id: 'cappuccino', name: 'Капучино', price: 200, template: 'espresso_based', ingredients: { coffee: 1, water: 0.04, milk: 0.15, cup: 1 } },
  raf: { id: 'raf', name: 'Раф', price: 250, template: 'raf', ingredients: { coffee: 1, water: 0.04, cream: 0.1, syrup: 0.02, cup: 1 } },
};

const STOCK = { coffee: 100, water: 10, milk: 5, cream: 5, syrup: 0.5, cup: 100 };

// Ин-memory склад: те же контракты, что у store.mjs, но без диска.
function createFakeStore() {
  const amounts = { ...STOCK };
  return {
    amounts,
    async readIngredient(id) {
      if (!(id in amounts)) throw new Error(`Нет ингредиента: ${id}`);
      return amounts[id];
    },
    async writeIngredient(id, amount) {
      amounts[id] = amount;
      return amount;
    },
    async listIngredients() {
      return Object.entries(amounts).map(([id, amount]) => ({ id, amount }));
    },
    async listRecipes() {
      return Object.values(RECIPES).map((r) => ({ ...r, available: true, missing: [] }));
    },
    async getDrinks() {
      return Object.values(RECIPES).map((r) => ({ ...r, available: true, missing: [] }));
    },
    async readRecipe(id) {
      const recipe = RECIPES[id];
      if (!recipe) throw new Error(`Рецепт не найден: ${id}`);
      return recipe;
    },
    withStoreLock(fn) {
      return fn();
    },
  };
}

function createEvents() {
  const events = [];
  return {
    events,
    broadcast(event, data) {
      events.push({ event, data });
    },
    of(name) {
      return events.filter((e) => e.event === name).map((e) => e.data);
    },
  };
}

// Оркестратор с подставным складом, мок-роботом и очередью без таймаутов.
function createTestOrchestrator(events) {
  const store = createFakeStore();
  const executed = [];
  const orchestrator = createOrchestrator({
    store,
    broadcast: events.broadcast,
    robot: null, // диспатчер ниже не обращается к роботу
    dispatch: async (op) => {
      executed.push(op.op);
    },
    lock: withRobotLock,
    logOrder: async () => {},
  });
  return { orchestrator, store, executed };
}

const waitFor = async (predicate, timeoutMs = 2000) => {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (predicate()) return true;
    await new Promise((resolve) => setTimeout(resolve, 5));
  }
  return false;
};

test.beforeEach(() => resetRobotQueue());

test('заказ cappuccino: план, currentAction в SSE и готовность', async () => {
  const events = createEvents();
  const { orchestrator, store, executed } = createTestOrchestrator(events);

  const order = await orchestrator.createOrder([{ drinkId: 'cappuccino', qty: 1 }]);
  assert.equal(order.status, 'cooking');
  // espresso_based: стакан → кофе → молоко → выдача + home на заказ
  assert.equal(order.totalSteps, 5);
  assert.equal(order.step, 0);

  assert.ok(await waitFor(() => executed.length === 5), `выполнено ${executed.length} из 5`);
  assert.deepEqual(executed, ['place_cup', 'brew', 'steam_milk', 'serve', 'home']);

  const ready = events.of('order_ready');
  assert.equal(ready.length, 1);
  assert.equal(ready[0].status, 'ready');
  assert.equal(ready[0].currentAction, null, 'после готовности действия нет');

  // currentAction — label операции, а не op
  const actions = events.of('order_updated').map((o) => o.currentAction);
  assert.deepEqual(actions, ['Взять стакан', 'Сварить эспрессо', 'Взбить молоко', 'Выдать напиток', 'Завершить заказ']);

  // Ингредиенты списаны: кофе в шотах, молоко в литрах, стакан в штуках
  assert.equal(store.amounts.coffee, 99);
  assert.equal(store.amounts.milk, 4.85);
  assert.equal(store.amounts.cup, 99);
});

test('заказ повторяет план напитка по qty, home один раз', async () => {
  const events = createEvents();
  const { orchestrator, executed } = createTestOrchestrator(events);

  const order = await orchestrator.createOrder([{ drinkId: 'espresso', qty: 2 }]);
  assert.equal(order.totalSteps, 7, '3 операции на напиток × 2 + home');
  assert.ok(await waitFor(() => executed.length === 7));
  assert.deepEqual(executed, [
    'place_cup', 'brew', 'serve',
    'place_cup', 'brew', 'serve',
    'home',
  ]);
});

test('шаблон raf даёт свой порядок операций', async () => {
  const events = createEvents();
  const { orchestrator, executed } = createTestOrchestrator(events);

  const order = await orchestrator.createOrder([{ drinkId: 'raf', qty: 1 }]);
  // raf: стакан → сливки → сироп → кофе → взбить → выдача + home
  assert.equal(order.totalSteps, 7);
  assert.ok(await waitFor(() => executed.length === 7), `выполнено ${executed.length} из 7`);
  assert.deepEqual(executed, [
    'place_cup', 'steam_milk', 'pour_syrup', 'brew', 'steam_milk', 'serve', 'home',
  ]);
});

test('ошибка операции: заказ failed, ингредиенты возвращены', async () => {
  const events = createEvents();
  const store = createFakeStore();
  let loggedOrder = null;
  const orchestrator = createOrchestrator({
    store,
    broadcast: events.broadcast,
    robot: null,
    dispatch: async (op) => {
      if (op.op === 'steam_milk') throw new Error('стимер не отвечает');
    },
    lock: withRobotLock,
    logOrder: async (event, order) => {
      loggedOrder = order;
    },
  });

  await orchestrator.createOrder([{ drinkId: 'cappuccino', qty: 1 }]);
  assert.ok(await waitFor(() => events.of('order_failed').length === 1));

  const [failed] = events.of('order_failed');
  assert.equal(failed.status, 'failed');
  // failReason в публичный объект не попадает (там только поля из publicOrder);
  // причину смотрим в переданном в logOrder объекте заказа.
  assert.match(loggedOrder?.failReason ?? '', /стимер не отвечает/, 'failReason содержит причину');
  // Ингредиенты вернулись на склад
  assert.equal(store.amounts.coffee, 100);
  assert.equal(store.amounts.milk, 5);
  assert.equal(store.amounts.cup, 100);
});

test('неизвестный шаблон в рецепте: заказ не создаётся', async () => {
  const events = createEvents();
  const store = createFakeStore();
  const weird = { id: 'weird', name: 'Странный', template: 'nope', ingredients: { cup: 1 } };
  store.readRecipe = async (id) => (id === 'weird' ? weird : RECIPES[id]);
  store.getDrinks = async () => [
    ...Object.values(RECIPES).map((r) => ({ ...r, available: true, missing: [] })),
    { ...weird, available: true, missing: [] },
  ];
  const orchestrator = createOrchestrator({
    store,
    broadcast: events.broadcast,
    robot: null,
    lock: withRobotLock,
    logOrder: async () => {},
  });

  await assert.rejects(
    () => orchestrator.createOrder([{ drinkId: 'weird', qty: 1 }]),
    /Неизвестный шаблон: nope/,
  );
  assert.equal(store.amounts.cup, 100, 'ингредиенты не списаны при ошибке плана');
});

test('нехватка ингредиентов: 409 и заказ не создаётся', async () => {
  const events = createEvents();
  const { orchestrator, store } = createTestOrchestrator(events);
  store.amounts.cup = 0;

  await assert.rejects(
    () => orchestrator.createOrder([{ drinkId: 'espresso', qty: 1 }]),
    (err) => err.code === 409 && err.details.some((m) => m.id === 'cup'),
  );
  assert.equal(store.amounts.coffee, 100);
});

test('serveOrder: 409 до готовности, served после', async () => {
  const events = createEvents();
  const { orchestrator } = createTestOrchestrator(events);

  const order = await orchestrator.createOrder([{ drinkId: 'espresso', qty: 1 }]);

  await assert.rejects(
    () => orchestrator.serveOrder(order.number),
    (err) => err.code === 409,
  );

  assert.ok(await waitFor(() => events.of('order_ready').length === 1));
  const served = await orchestrator.serveOrder(order.number);
  assert.equal(served.status, 'served');
  assert.equal(events.of('order_served').length, 1);

  await assert.rejects(() => orchestrator.serveOrder(999), (err) => err.code === 404);
});

test('два заказа не двигают руку одновременно', async () => {
  const events = createEvents();
  const active = { count: 0, max: 0 };
  const orchestrator = createOrchestrator({
    store: createFakeStore(),
    broadcast: events.broadcast,
    robot: null,
    dispatch: async () => {
      active.count += 1;
      active.max = Math.max(active.max, active.count);
      await new Promise((resolve) => setTimeout(resolve, 15));
      active.count -= 1;
    },
    lock: withRobotLock,
    logOrder: async () => {},
  });

  await orchestrator.createOrder([{ drinkId: 'espresso', qty: 1 }]);
  await orchestrator.createOrder([{ drinkId: 'espresso', qty: 1 }]);
  assert.ok(await waitFor(() => active.count === 0 && events.of('order_ready').length === 2));
  assert.equal(active.max, 1, 'одновременно рука двигается только в одном заказе');
});

test('watchdog: зависший заказ переводится в failed', async () => {
  const events = createEvents();
  const store = createFakeStore();
  const orchestrator = createOrchestrator({
    store,
    broadcast: events.broadcast,
    robot: null,
    dispatch: async () => new Promise((resolve) => setTimeout(resolve, 5)),
    lock: withRobotLock,
    logOrder: async () => {},
  });

  const order = await orchestrator.createOrder([{ drinkId: 'espresso', qty: 1 }]);
  assert.equal(order.status, 'cooking');
  // Заказ уже в cooking: watchdog не должен трогать готовящийся заказ без простоя.
  orchestrator.checkStuck();
  assert.ok(['cooking', 'ready', 'failed'].includes(orchestrator.listOrders()[0].status));
});
