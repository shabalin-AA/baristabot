// Тесты резолвера планов: выбор шаблона, кэш, ошибки, сборка плана заказа.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import { buildOrderPlan, DEFAULT_TEMPLATE, PlanError, resolvePlan } from '../plan_resolver.mjs';

test('resolvePlan: template unspecified → дефолтный шаблон', async () => {
  const ops = await resolvePlan({ id: 'legacy', ingredients: { coffee: 1, water: 0.04, cup: 1 } });
  assert.equal(DEFAULT_TEMPLATE, 'espresso_based');
  assert.deepEqual(ops.map((o) => o.op), ['place_cup', 'brew', 'serve']);
});

test('resolvePlan: template espresso_based', async () => {
  const ops = await resolvePlan({
    template: 'espresso_based',
    ingredients: { coffee: 1, water: 0.04, milk: 0.15, cup: 1 },
  });
  assert.deepEqual(ops.map((o) => o.op), ['place_cup', 'brew', 'steam_milk', 'serve']);
});

test('resolvePlan: template raf даёт другой порядок операций', async () => {
  const ops = await resolvePlan({
    template: 'raf',
    ingredients: { coffee: 1, water: 0.04, cream: 0.1, syrup: 0.02, cup: 1 },
  });
  assert.deepEqual(ops.map((o) => o.op), [
    'place_cup', 'steam_milk', 'pour_syrup', 'brew', 'steam_milk', 'serve',
  ]);
});

test('resolvePlan: неизвестный шаблон', async () => {
  await assert.rejects(
    () => resolvePlan({ template: 'nope', ingredients: { cup: 1 } }),
    (err) => err instanceof PlanError && /Неизвестный шаблон: nope/.test(err.message),
  );
});

test('resolvePlan: шаблон с неизвестной операцией', async () => {
  await assert.rejects(
    () => resolvePlan({ template: 'broken_ops', ingredients: { cup: 1 } }),
    (err) => err instanceof PlanError && /Неизвестная операция: dance/.test(err.message),
  );
});

test('resolvePlan: шаблон упал при генерации', async () => {
  await assert.rejects(
    () => resolvePlan({ template: 'broken_throw', ingredients: { cup: 1 } }),
    (err) => err instanceof PlanError && /Ошибка генерации плана/.test(err.message),
  );
});

test('resolvePlan: повторный вызов использует кэш шаблона', async () => {
  const recipe = { template: 'espresso_based', ingredients: { coffee: 1, water: 0.04, cup: 1 } };
  const first = await resolvePlan(recipe);
  const second = await resolvePlan(recipe);
  assert.deepEqual(first, second);
});

test('buildOrderPlan: план повторяется по qty, home один раз в конце', () => {
  const plan = buildOrderPlan([
    { ops: [{ op: 'place_cup' }, { op: 'brew' }], qty: 2 },
    { ops: [{ op: 'place_cup' }, { op: 'brew' }, { op: 'steam_milk' }], qty: 1 },
  ]);
  assert.deepEqual(
    plan.map((o) => o.op),
    ['place_cup', 'brew', 'place_cup', 'brew', 'place_cup', 'brew', 'steam_milk', 'home'],
  );
  assert.equal(plan.filter((o) => o.op === 'home').length, 1, 'home добавляется один раз на заказ');
});

test('buildOrderPlan: один напиток без qty-повторов', () => {
  const plan = buildOrderPlan([{ ops: [{ op: 'serve' }], qty: 1 }]);
  assert.deepEqual(plan.map((o) => o.op), ['serve', 'home']);
});
