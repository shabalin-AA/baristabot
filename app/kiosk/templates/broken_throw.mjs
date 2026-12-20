// Test fixture: шаблон, который падает при генерации плана.
// Нужен, чтобы проверять оборачивание ошибок в PlanError.

export default function buildPlan() {
  throw new Error('намеренный сбой шаблона');
}
