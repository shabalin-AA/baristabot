// Файловое хранилище данных: склад ингредиентов и рецепты.
// ingredients/<id>  — текстовый файл с остатком (число)
// recipes/<id>.json — { name, price, ingredients: { <id>: количество } }
//
// Данные читаются с диска при каждом запросе, поэтому внешние правки файлов
// сразу видны API. fs.watch используется только чтобы пинать SSE-клиентов.

import { promises as fs } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.dirname(fileURLToPath(import.meta.url));
export const INGREDIENTS_DIR = path.join(ROOT, 'ingredients');
export const RECIPES_DIR = path.join(ROOT, 'recipes');

export async function listIngredients() {
  const names = await fs.readdir(INGREDIENTS_DIR);
  const result = [];
  for (const id of names.sort()) {
    const raw = await fs.readFile(path.join(INGREDIENTS_DIR, id), 'utf8');
    const value = Number.parseFloat(raw.trim());
    if (!Number.isFinite(value)) continue;
    result.push({ id, amount: value });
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
    drinks.push({ id, name: recipe.name ?? id, price: recipe.price ?? 0, ingredients: recipe.ingredients ?? {} });
  }
  return drinks;
}

export async function readRecipe(id) {
  const raw = await fs.readFile(path.join(RECIPES_DIR, `${id}.json`), 'utf8');
  return JSON.parse(raw);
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