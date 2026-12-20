// Тесты шаблонов планов: чистые функции, без робота и склада.

import { test } from 'node:test';
import assert from 'node:assert/strict';
import espressoBased from '../templates/espresso_based.mjs';
import raf from '../templates/raf.mjs';

const ops = (recipe) => espressoBased(recipe).map((o) => o.op);

test('espresso_based: эспрессо — стакан, кофе, выдача', () => {
  const plan = espressoBased({ id: 'espresso', ingredients: { coffee: 1, water: 0.04, cup: 1 } });
  assert.deepEqual(ops({ ingredients: { coffee: 1, water: 0.04, cup: 1 } }), ['place_cup', 'brew', 'serve']);
  assert.deepEqual(plan[1].params, { shots: 1, volume_ml: 40 });
});

test('espresso_based: капучино добавляет взбивание молока', () => {
  const recipe = { id: 'cappuccino', ingredients: { coffee: 1, water: 0.04, milk: 0.15, cup: 1 } };
  assert.deepEqual(ops(recipe), ['place_cup', 'brew', 'steam_milk', 'serve']);
  const brew = espressoBased(recipe).find((o) => o.op === 'brew');
  assert.equal(brew.params.shots, 1, 'кофе измеряется в шотах');
  const milk = espressoBased(recipe).find((o) => o.op === 'steam_milk');
  assert.equal(milk.params.volume_ml, 150, 'литры переводятся в миллилитры');
});

test('espresso_based: американо с водой в литрах', () => {
  const recipe = { id: 'americano', ingredients: { coffee: 1, water: 0.15, cup: 1 } };
  assert.equal(espressoBased(recipe).find((o) => o.op === 'brew').params.volume_ml, 150);
});

test('espresso_based: у каждого шага есть label для табло', () => {
  const recipe = { id: 'latte', ingredients: { coffee: 1, water: 0.04, milk: 0.2, cup: 1 } };
  for (const op of espressoBased(recipe)) {
    assert.equal(typeof op.label, 'string');
    assert.ok(op.label.length > 0, `пустой label у ${op.op}`);
  }
});

test('raf: сливки → сироп → кофе → взбить → выдача', () => {
  const recipe = {
    id: 'raf',
    template: 'raf',
    ingredients: { coffee: 1, water: 0.04, cream: 0.1, syrup: 20, cup: 1 },
  };
  assert.deepEqual(raf(recipe).map((o) => o.op), [
    'place_cup', 'steam_milk', 'pour_syrup', 'brew', 'steam_milk', 'serve',
  ]);
  assert.equal(raf(recipe).find((o) => o.op === 'pour_syrup').params.volume_ml, 20);
});

test('raf: без сиропа шаг пропускается', () => {
  const recipe = { ingredients: { coffee: 1, water: 0.04, cream: 0.1, cup: 1 } };
  assert.deepEqual(raf(recipe).map((o) => o.op), ['place_cup', 'steam_milk', 'brew', 'steam_milk', 'serve']);
});

test('шаблоны не мутируют входной рецепт', () => {
  const recipe = { id: 'latte', ingredients: { coffee: 1, water: 0.04, milk: 0.2, cup: 1 } };
  const snapshot = JSON.stringify(recipe);
  espressoBased(recipe);
  raf(recipe);
  assert.equal(JSON.stringify(recipe), snapshot);
});
