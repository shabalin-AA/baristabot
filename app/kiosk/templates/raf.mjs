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

  const milkL = (ing.cream ?? 0) + (ing.milk ?? 0);
  if (milkL > 0) {
    ops.push({
      op: 'steam_milk',
      label: 'Налить сливки',
      params: { volume_l: milkL },
    });
  }

  if ((ing.syrup ?? 0) > 0) {
    ops.push({
      op: 'pour_syrup',
      label: 'Добавить сироп',
      params: { volume_l: ing.syrup },
    });
  }

  ops.push({
    op: 'brew',
    label: 'Сварить эспрессо',
    params: {
      shots: ing.coffee ?? 1,
      volume_l: ing.water ?? 0,
    },
  });

  ops.push({
    op: 'steam_milk',
    label: 'Взбить сливки',
    params: { volume_l: milkL },
  });

  ops.push({
    op: 'serve',
    label: 'Выдать напиток',
    params: {},
  });

  return ops;
}
