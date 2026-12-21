# Спецификация: слой преобразования рецептов в планы

## Что нужно реализовать

### 1. Реестр ингредиентов с категориями

**Файл:** `config/ingredients.json`

Структура: категории (base, milk, syrup, topping) → ингредиенты → метаданные (название, единица измерения, источник, операция).

Каждый ингредиент указывает, какую операцию выполнять и с какими параметрами. Например, `steamed_milk` → операция `steam_milk`, параметр `volume_ml`.

**Интеграция:** сейчас `store.mjs` читает файлы из `ingredients/` как плоский список. Нужно добавить чтение `ingredients.json` и маппинг ингредиентов на категории.

---

### 2. JS-шаблоны планов

**Папка:** `templates/`

Каждый шаблон — JS-функция, которая принимает рецепт и возвращает массив операций.

**Минимальный набор для старта:**
- `espresso_based.mjs` — для классики (эспрессо, американо, капучино, латте)
- `raf.mjs` — для рафов (сливки → сироп → кофе → взбить)

**Контракт шаблона:**
- Вход: объект рецепта (id, ingredients, options)
- Выход: массив операций `{ op, label, params }`
- Операции: `place_cup`, `brew`, `steam_milk`, `pour_syrup`, `serve`, `home`

**Интеграция:** шаблоны загружаются динамически через `import()` при генерации плана.

---

### 3. Резолвер планов

**Файл:** `plan_resolver.mjs`

Функция `resolvePlan(recipe)`:
1. Читает `recipe.template` (например, "espresso_based")
2. Динамически импортирует `templates/{template}.mjs`
3. Вызывает шаблон с рецептом
4. Возвращает массив операций

**Обработка ошибок:**
- Шаблон не найден → ошибка "Неизвестный шаблон: {template}"
- Шаблон упал → ошибка "Ошибка генерации плана: {message}"

**Интеграция:** вызывается из `orchestrator.mjs` вместо `buildSteps()`.

---

### 4. Обновление формата рецептов

**Текущий формат:** `{ id, name, price, ingredients }`

**Новый формат:** `{ id, name, price, template, ingredients }`

Поле `template` — ссылка на шаблон (например, "espresso_based").

**Миграция:** добавить поле `template` во все существующие рецепты. Для обратной совместимости: если `template` не указан, использовать дефолтный шаблон "espresso_based".

---

### 5. Обновление оркестратора

**Текущая логика:** `cook()` использует `buildSteps()` с захардкоженными шагами и таймерами.

**Новая логика:**
1. Загрузить рецепт
2. Вызвать `resolvePlan(recipe)` → получить план
3. Для каждой операции плана:
   - Отправить SSE `order_updated` с `currentAction` (из `label`)
   - Вызвать метод `RobotClient` по типу операции (пока мок с таймером)
4. При успехе → `completeOrder()`
5. При ошибке → `failOrder()` с причиной

**Интеграция:** заменить `buildSteps()` на `resolvePlan()`, добавить диспатчер операций.

---

### 6. Диспатчер операций

**Файл:** `ops/registry.mjs`

Маппинг операций на методы `RobotClient`:
- `place_cup` → `robot.moveTo(cupDispenser)` + `robot.closeGripper()`
- `brew` → `robot.moveTo(coffeeMachine)` + `robot.pressButton()` + `wait()`
- `steam_milk` → `robot.moveTo(milkSteamer)` + `wait()`
- `pour_syrup` → `robot.moveTo(syrupDispenser)` + `wait()`
- `serve` → `robot.moveTo(servingTray)` + `robot.openGripper()`
- `home` → `robot.home()`

**Интеграция:** диспатчер вызывается из `cook()` для каждой операции плана.

---

### 7. Конфигурация позиций

**Файл:** `config/positions.json`

Координаты всех точек: `cupDispenser`, `coffeeMachine`, `milkSteamer`, `syrupDispenser`, `servingTray`, `home`.

**Интеграция:** диспатчер операций читает позиции из конфига.

---

## Что не меняется

- **store.mjs** — продолжает читать ингредиенты и рецепты, добавляется только чтение `ingredients.json`
- **sse.mjs** — без изменений
- **server.mjs** — без изменений (кроме инициализации резолвера)
- **UI** — без изменений (получает те же SSE события)

---

## Порядок реализации

1. Создать `config/ingredients.json` с категориями и операциями
2. Создать `templates/espresso_based.mjs` и `templates/raf.mjs`
3. Создать `plan_resolver.mjs`
4. Обновить рецепты: добавить поле `template`
5. Создать `ops/registry.mjs` с маппингом операций
6. Создать `config/positions.json`
7. Обновить `orchestrator.mjs`: заменить `buildSteps()` на `resolvePlan()`, добавить диспатчер
8. Обновить `store.mjs`: добавить чтение `ingredients.json`
9. Протестировать end-to-end с мок-роботом

---

## Критерии готовности

- [ ] Рецепт с `template: "espresso_based"` генерирует корректный план
- [ ] Рецепт с `template: "raf"` генерирует корректный план (другой порядок операций)
- [ ] Оркестратор исполняет план через мок-робот
- [ ] SSE `order_updated` содержит `currentAction` из `label` операции
- [ ] Ошибка в шаблоне → заказ в `failed` с понятной причиной
- [ ] Старые рецепты без `template` работают (фолбэк на "espresso_based")
