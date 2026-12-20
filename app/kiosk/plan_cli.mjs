// Отладочная утилита: напечатать план напитка без робота.
// Запуск: npm run plan -- cappuccino

import { readRecipe } from './store.mjs';
import { resolvePlan, DEFAULT_TEMPLATE } from './plan_resolver.mjs';

const drinkId = process.argv[2];
if (!drinkId) {
  console.error('Использование: npm run plan -- <drinkId>');
  process.exit(1);
}

try {
  const recipe = await readRecipe(drinkId);
  const ops = await resolvePlan(recipe);
  console.log(`\n${recipe.name} (${drinkId}) — шаблон: ${recipe.template ?? DEFAULT_TEMPLATE}\n`);
  ops.forEach((op, i) => {
    const params = Object.entries(op.params ?? {})
      .map(([k, v]) => `${k}=${v}`)
      .join(', ');
    console.log(`  ${i + 1}. ${op.op.padEnd(12)} ${op.label}${params ? `  (${params})` : ''}`);
  });
  console.log();
} catch (err) {
  console.error(`Ошибка: ${err.message}`);
  process.exit(1);
}
