// Шаблон плана для рафов: сливки → сироп → кофе → взбить → выдача.
// Чистая функция: получает рецепт, возвращает операции. Без I/O и знания о роботе.

export default function buildPlan(recipe) {
  const ing = recipe.ingredients ?? {};
  const ops = [];

  ops.push({
    op: 'place_cup',
    label: 'Взять стакан',
    params: { count: ing.cup ?? 1 },
  });

  const milkMl = toMl((ing.cream ?? 0) + (ing.milk ?? 0));
  if (milkMl > 0) {
    ops.push({
      op: 'steam_milk',
      label: 'Налить сливки',
      params: { volume_ml: milkMl },
    });
  }

  if ((ing.syrup ?? 0) > 0) {
    ops.push({
      op: 'pour_syrup',
      label: 'Добавить сироп',
      params: { volume_ml: ing.syrup },
    });
  }

  ops.push({
    op: 'brew',
    label: 'Сварить эспрессо',
    params: {
      shots: ing.coffee ?? 1,
      volume_ml: toMl(ing.water ?? 0),
    },
  });

  ops.push({
    op: 'steam_milk',
    label: 'Взбить сливки',
    params: { volume_ml: milkMl },
  });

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
