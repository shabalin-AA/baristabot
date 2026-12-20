// Шаблон плана для классических эспрессо-напитков:
// стакан → эспрессо → [молоко] → выдача.
// Чистая функция: получает рецепт, возвращает операции. Без I/O и знания о роботе.

export default function buildPlan(recipe) {
  const ing = recipe.ingredients ?? {};
  const ops = [];

  ops.push({
    op: 'place_cup',
    label: 'Взять стакан',
    params: { count: ing.cup ?? 1 },
  });

  ops.push({
    op: 'brew',
    label: 'Сварить эспрессо',
    params: {
      shots: ing.coffee ?? 1,
      volume_ml: toMl(ing.water ?? 0),
    },
  });

  if ((ing.milk ?? 0) > 0 || (ing.cream ?? 0) > 0) {
    const volumeMl = toMl((ing.milk ?? 0) + (ing.cream ?? 0));
    ops.push({
      op: 'steam_milk',
      label: 'Взбить молоко',
      params: { volume_ml: volumeMl },
    });
  }

  ops.push({
    op: 'serve',
    label: 'Выдать напиток',
    params: {},
  });

  return ops;
}

// Ингредиенты хранятся в литрах (см. store.mjs), операции робота — в миллилитрах.
function toMl(liters) {
  return Math.round(liters * 1000);
}
