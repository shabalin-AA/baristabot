// Файловое хранилище данных: склад ингредиентов и рецепты.
// ingredients/<id>         — текстовый файл с остатком (число)
// config/ingredients.json — метаданные ингредиентов (категория, единица, источник, операция)
// recipes/<id>.json       — { name, price, template, ingredients: { <id>: количество } }
//
// Единицы измерения ингредиентов — СИ (литры), задаются в config/ingredients.json:
//   coffee — граммы (например, 18 г на порцию эспрессо),
//   milk   — литры (0.15 л = 150 мл молока),
//   water  — литры (0.04 л = 40 мл воды),
//   syrup  — литры,
//   cup    — штуки (1 стакан на напиток).
// Важно: и остаток, и количество в рецепте должны быть в одной единице.
//
// Данные читаются с диска при каждом запросе, поэтому внешние правки файлов
// сразу видны API. fs.watch используется только чтобы пинать SSE-клиентов.

import { promises as fs } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.dirname(fileURLToPath(import.meta.url));
export const INGREDIENTS_DIR = path.join(ROOT, 'ingredients');
export const RECIPES_DIR = path.join(ROOT, 'recipes');
export const CONFIG_DIR = path.join(ROOT, 'config');
const INGREDIENTS_CONFIG = path.join(CONFIG_DIR, 'ingredients.json');

// Метаданные ингредиентов читаются с диска при каждом обращении (как и
// остальные данные киоска): правка config/ingredients.json видна без
// перезапуска. Кэш — только для однотипных запросов внутри одного API-вызова.
export async function readIngredientsConfig() {
  const raw = await fs.readFile(INGREDIENTS_CONFIG, 'utf8');
  const parsed = JSON.parse(raw);
  return {
    categories: parsed.categories ?? {},
    ingredients: parsed.ingredients ?? {},
  };
}

// Метаданные одного ингредиента по id. null — если ингредиента нет в конфиге.
export async function readIngredientMeta(id) {
  const { ingredients } = await readIngredientsConfig();
  return ingredients[id] ?? null;
}

export async function listIngredients() {
  const names = await fs.readdir(INGREDIENTS_DIR);
  const { ingredients: meta } = await readIngredientsConfig();
  const result = [];
  for (const id of names.sort()) {
    const raw = await fs.readFile(path.join(INGREDIENTS_DIR, id), 'utf8');
    const value = Number.parseFloat(raw.trim());
    if (!Number.isFinite(value)) continue;
    const m = meta[id] ?? {};
    result.push({
      id,
      amount: value,
      category: m.category ?? null,
      unit: m.unit ?? null,
      op: m.op ?? null,
    });
  }
  return result;
}

export async function readIngredient(id) {
  const raw = await fs.readFile(path.join(INGREDIENTS_DIR, id), 'utf8');
  const value = Number.parseFloat(raw.trim());
  if (!Number.isFinite(value)) throw new Error(`Некорректный остаток ингредиента: ${id}`);
  return value;
}

export async function writeIngredient(id, amount) {
  const rounded = Math.round(amount * 1000) / 1000;
  await fs.writeFile(path.join(INGREDIENTS_DIR, id), String(rounded), 'utf8');
  return rounded;
}

export async function listRecipes() {
  const names = await fs.readdir(RECIPES_DIR);
  const drinks = [];
  for (const file of names.sort()) {
    if (!file.endsWith('.json')) continue;
    const id = path.basename(file, '.json');
    const raw = await fs.readFile(path.join(RECIPES_DIR, file), 'utf8');
    const recipe = JSON.parse(raw);
    drinks.push({
      id,
      name: recipe.name ?? id,
      price: recipe.price ?? 0,
      template: recipe.template ?? null,
      ingredients: recipe.ingredients ?? {},
    });
  }
  return drinks;
}

export async function readRecipe(id) {
  const raw = await fs.readFile(path.join(RECIPES_DIR, `${id}.json`), 'utf8');
  return JSON.parse(raw);
}

// Валидация рецептов против склада и метаданных: неизвестные ингредиенты
// и ингредиенты без метаданных — ошибка конфигурации.
// Вызывается при старте; проблемные рецепты логируются и исключаются из выдачи.
export async function validateRecipes() {
  const [names, { ingredients: meta }] = await Promise.all([
    fs.readdir(INGREDIENTS_DIR),
    readIngredientsConfig().catch((err) => {
      console.error('config/ingredients.json:', err.message);
      return { ingredients: {} };
    }),
  ]);
  const known = new Set(names);
  const problems = [];
  for (const drink of await listRecipes()) {
    for (const ingId of Object.keys(drink.ingredients)) {
      if (!known.has(ingId)) {
        problems.push(`Рецепт "${drink.id}": ингредиент "${ingId}" не найден на складе (recipes/${drink.id}.json)`);
      } else if (!meta[ingId]) {
        problems.push(`Рецепт "${drink.id}": ингредиент "${ingId}" не описан в config/ingredients.json`);
      }
    }
  }
  for (const problem of problems) console.error('ВАЛИДАЦИЯ РЕЦЕПТОВ:', problem);
  return problems;
}

// Последовательное выполнение операций: защита от гонок при одновременном
// резервировании ингредиентов несколькими терминалами. Операции ставятся в
// очередь и не пересекаются по времени (check-then-act атомарен).
let queue = Promise.resolve();
export function withStoreLock(fn) {
  const result = queue.then(fn);
  queue = result.catch(() => {}); // ошибка не ломает очередь
  return result;
}

// Список напитков + доступность по текущим остаткам на складе.
export async function getDrinks() {
  const [drinks, ingredients] = await Promise.all([listRecipes(), listIngredients()]);
  const stock = new Map(ingredients.map((i) => [i.id, i.amount]));
  return drinks.map((drink) => {
    const missing = [];
    let available = true;
    for (const [ingId, needed] of Object.entries(drink.ingredients)) {
      const rest = stock.get(ingId);
      if (rest === undefined || rest < needed) {
        available = false;
        missing.push({ id: ingId, needed, rest: rest ?? 0 });
      }
    }
    return { ...drink, available, missing };
  });
}