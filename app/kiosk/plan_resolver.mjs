// Резолвер планов: рецепт → массив операций.
// Шаблон выбирается по полю recipe.template и загружается динамически из
// templates/<template>.mjs; шаблоны кэшируются, т.к. импорт на каждый заказ
// делать не нужно.

import { isKnownOp } from './ops/registry.mjs';

export const DEFAULT_TEMPLATE = 'espresso_based';

// Ошибка конфигурации/генерации плана: текст уже пригоден для failReason.
export class PlanError extends Error {}

/** @type {Map<string, Function>} template -> функция построения плана */
const templateCache = new Map();

async function loadTemplate(name) {
  if (templateCache.has(name)) return templateCache.get(name);
  let module;
  try {
    module = await import(`./templates/${name}.mjs`);
  } catch (err) {
    // Отличаем «файла нет» от «шаблон упал при загрузке»: первое — ошибка
    // конфигурации, второе — баг в коде шаблона.
    if (err?.code === 'ERR_MODULE_NOT_FOUND' || err?.code === 'ENOENT') {
      throw new PlanError(`Неизвестный шаблон: ${name}`);
    }
    throw new PlanError(`Ошибка генерации плана: ${err.message}`);
  }
  if (typeof module.default !== 'function') {
    throw new PlanError(`Шаблон "${name}" не экспортирует функцию по умолчанию`);
  }
  templateCache.set(name, module.default);
  return module.default;
}

// Рецепт → [{ op, label, params }]. template не указан → дефолтный шаблон.
export async function resolvePlan(recipe) {
  const name = recipe?.template ?? DEFAULT_TEMPLATE;
  const build = await loadTemplate(name);

  let ops;
  try {
    ops = build(recipe);
  } catch (err) {
    throw new PlanError(`Ошибка генерации плана: ${err.message}`);
  }
  if (!Array.isArray(ops) || ops.length === 0) {
    throw new PlanError(`Ошибка генерации плана: шаблон "${name}" вернул пустой план`);
  }

  for (const step of ops) {
    if (!step || typeof step.op !== 'string') {
      throw new PlanError(`Ошибка генерации плана: операция без поля op (шаблон "${name}")`);
    }
    if (!isKnownOp(step.op)) {
      throw new PlanError(`Неизвестная операция: ${step.op} (шаблон "${name}")`);
    }
  }
  return ops;
}

// План на весь заказ: план каждого напитка повторяется по qty, в конец
// добавляется возврат руки в home (один раз на заказ, а не на напиток).
export function buildOrderPlan(drinkPlans) {
  const ops = [];
  for (const { ops: plan, qty } of drinkPlans) {
    for (let i = 0; i < qty; i += 1) ops.push(...plan);
  }
  ops.push({ op: 'home', label: 'Завершить заказ', params: {} });
  return ops;
}
