# API киоска

Базовый URL: `http://localhost:3000`

## REST

### `GET /drinks`

Список напитков с актуальной доступностью по остаткам на складе.

Ответ `200`:

```json
[
  {
    "id": "cappuccino",
    "name": "Капучино",
    "price": 200,
    "template": "espresso_based",
    "ingredients": { "coffee": 1, "water": 0.04, "milk": 0.15, "cup": 1 },
    "available": true,
    "missing": []
  }
]
```

`missing` — нехватка по ингредиентам (`needed` / `rest`), заполняется у недоступных напитков.
`template` — имя шаблона плана движений (`recipes/<id>.json`); без него используется `espresso_based`.

Единицы ингредиентов задаются в `config/ingredients.json`: `coffee` — шоты эспрессо (1 шот = 36 г / 25 с), `milk`/`water`/`syrup` — литры, `cup` — штуки.

### Шаблоны планов

| Шаблон | Операции |
|---|---|
| `espresso_based` (по умолчанию) | `place_cup` → `brew` → `steam_milk` (если есть молоко) → `serve` |
| `raf` | `place_cup` → `steam_milk` (сливки) → `pour_syrup` → `brew` → `steam_milk` (взбить) → `serve` |

Доступные операции: `place_cup`, `brew`, `steam_milk`, `pour_syrup`, `serve`, `home`.
В конец плана заказа добавляется `home` (один раз); план напитка повторяется по `qty`.
Свойства операций берутся из рецепта: `brew` → `{ shots, volume_l }`, `steam_milk`/`pour_syrup` → `{ volume_l }` (объёмы в литрах).

Отладка без робота: `npm run plan -- <drinkId>` печатает план напитка.

### `POST /orders`

Создание заказа. Принимает список позиций с количеством.

Запрос:

```json
{ "items": [ { "drinkId": "espresso", "qty": 2 }, { "drinkId": "cappuccino", "qty": 1 } ] }
```

Ответ `201`:

```json
{
  "number": 1,
  "items": [
    { "drinkId": "espresso", "drinkName": "Эспрессо", "qty": 2 },
    { "drinkId": "cappuccino", "drinkName": "Капучино", "qty": 1 }
  ],
  "status": "cooking",
  "step": 1,
  "totalSteps": 9,
  "currentAction": "Взять стакан",
  "createdAt": 1797699299415
}
```

`step` / `totalSteps` — прогресс по операциям плана; `currentAction` — `label` текущей операции (на табло).

Ошибки:
- `400` — некорректное тело запроса;
- `404` — напиток не найден;
- `409` — нехватка ингредиентов (в `details` — чего именно).

### `GET /orders`

Список заказов: готовящиеся (`cooking`), готовые к выдаче (`ready`), выданные (`served`, ненадолго) и упавшие (`failed`).

### `POST /orders/:number/serve`

Подтверждение выдачи заказа. Сейчас — ручной вызов (имитация), в планах — физический датчик в зоне выдачи.

Ответ `200` — объект заказа со `status: "served"`.

Ошибки:
- `404` — заказ не найден;
- `409` — заказ ещё не готов.

## SSE: `GET /events`

Поток событий `text/event-stream`. События:

| Событие | Когда |
|---|---|
| `drinks_updated` | изменились остатки ингредиентов (перерисовать меню) |
| `order_created` | заказ создан и попал в очередь |
| `order_updated` | изменился шаг приготовления (обновлены `currentAction`, `step`) |
| `order_ready` | заказ готов к выдаче |
| `order_served` | заказ выдан клиенту |
| `order_failed` | заказ упал с ошибкой (ингредиенты возвращены на склад) |

Каждое событие заказа содержит тот же объект, что и REST-ответ.

## Страницы

- `/` — терминал заказа (меню, корзина, подтверждение);
- `/status` — табло выдачи (номера заказов, статусы, подтверждение выдачи).