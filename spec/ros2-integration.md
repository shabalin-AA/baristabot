# Спецификация: интеграция с ROS 2 (MoveIt)

## Контекст

В репозитории уже есть:
- `ops/robot.mjs` — интерфейс `RobotClient` и фабрика `createRobot({ mode })`
- `ops/mock_robot.mjs` — мок-реализация с трассировкой вызовов
- `ops/registry.mjs` — диспатчер операций (`place_cup`, `brew`, `steam_milk`, `pour_syrup`, `serve`, `home`)
- `config/positions.json` — координаты точек в системе `openarm_left_base_link`
- `app/js/demo-move.mjs` — рабочий пример MoveGroup action client на `rclnodejs`

Сейчас `createRobot({ mode: 'moveit' })` падает с ошибкой "не реализован". Нужно реализовать.

---

## Цель

Создать файл `ops/moveit_robot.mjs` с реализацией `RobotClient` через ROS 2 MoveIt. После реализации переменная окружения `ROBOT=moveit` должна работать: оркестратор исполняет планы на реальном роботе (или в MuJoCo-симуляции через тот же MoveIt).

---

## Контракт интерфейса

Файл `ops/moveit_robot.mjs` должен экспортировать функцию `createMoveItRobot(options)`, возвращающую объект с методами:

```
{
  moveTo(position)    // position: { x, y, z, qx, qy, qz, qw }
  closeGripper()      // без параметров
  openGripper()       // без параметров
  pressButton()       // без параметров, ждёт actionMs('press_brew') из конфига
  waitFor(amount, unit) // amount: number, unit: 'volume_l' | 'volume_ml' | 'shots'
  home()              // без параметров, использует позицию 'home' из конфига
  trace               // массив строк (как в mock_robot)
  destroy()           // корректное завершение: отписка, shutdown rclnodejs
}
```

Все методы возвращают `Promise`. При ошибке — `reject` с объектом `{ code, message }`, где `code` — одно из:
- `TIMEOUT` — движение не уложилось в таймаут (30 сек по умолчанию)
- `UNREACHABLE` — IK не нашёл решение
- `COLLISION` — коллизия при планировании
- `HARDWARE` — проблема с железом (нет joint_states, отвалился контроллер)
- `NOT_READY` — ROS не инициализирован

---

## Поведение методов

### `moveTo(position)`

1. Получить текущее состояние суставов из `/joint_states` (подписка при инициализации)
2. Сформировать `MoveGroup.Goal`:
   - `group_name: 'left_arm'`
   - `workspace_parameters`: min_corner (-1,-1,-1), max_corner (1,1,1), frame_id `openarm_left_base_link`
   - `goal_constraints[0].position_constraints[0]`: target_point = position (x,y,z), tolerance 0.001
   - `goal_constraints[0].orientation_constraints[0]`: orientation (qx,qy,qz,qw), tolerance 0.01 по каждой оси
   - `start_state.joint_state`: актуальные joint_states
   - `num_planning_attempts: 5`
   - `allowed_planning_time: 5.0`
   - `max_velocity_scaling_factor: 0.5`
   - `max_acceleration_scaling_factor: 0.5`
   - `planning_options.plan_only: false` (сразу выполнять)
3. Отправить goal через action client на `/move_action`
4. Ждать результат с таймаутом 30 секунд
5. Если `error_code.val === 1` (SUCCESS) — resolve
6. Если `error_code.val === -31` (NO_IK_SOLUTION) — reject с `UNREACHABLE`
7. Если `error_code.val === -11` (COLLISION) — reject с `COLLISION`
8. Если таймаут — отменить goal, reject с `TIMEOUT`

### `closeGripper()` / `openGripper()`

Пока мок: логировать в trace, ждать 300 мс. Реальное управление gripper — отдельная итерация (требует отдельного action client на `/left_gripper_controller/follow_joint_trajectory`).

### `pressButton()`

Мок: логировать в trace, ждать `actionMs('press_brew')` из конфига.

### `waitFor(amount, unit)`

Мок: логировать в trace, спать пропорционально amount (как в mock_robot).

### `home()`

Вызвать `moveTo(positions.home)` из конфига.

### `destroy()`

1. Отменить активный goal (если есть)
2. Уничтожить action client
3. Отписаться от `/joint_states`
4. Вызвать `node.stop()` и `rclnodejs.shutdown()`

---

## Инициализация

`createMoveItRobot(options)` должна:

1. Проверить наличие `rclnodejs` (dynamic import, чтобы не ломать тесты без ROS)
2. Вызвать `rclnodejs.init()`
3. Создать node `barista_moveit_client`
4. Подписаться на `/joint_states` (QoS: best_effort, depth 1) — сохранять последнее сообщение
5. Создать action client на `moveit_msgs/action/MoveGroup` с именем `/move_action`
6. Вызвать `rclnodejs.spin(node)` в фоне
7. Ждать появления action сервера (таймаут 15 секунд)
8. Если сервер не появился — reject с `NOT_READY`
9. Вернуть объект с методами

**Важно:** инициализация асинхронная. `createMoveItRobot` возвращает `Promise<RobotClient>`.

---

## Обработка ошибок и edge cases

### ROS недоступен при старте
- Логировать ошибку
- Фолбэк на мок-робот (оркестратор продолжает работать)
- В `server.mjs` при старте: если `createRobot({ mode: 'moveit' })` упал — использовать мок

### Движение не удалось (IK/collision)
- Логировать в `orders.log` с кодом ошибки
- Перевести заказ в `failed`
- Вернуть ингредиенты
- НЕ пытаться автоматически повторить (решение принимает оркестратор)

### joint_states не приходят
- Таймаут 10 секунд при инициализации
- Если не пришли — reject с `HARDWARE`
- В процессе работы: использовать последнее известное состояние

### rclnodejs крашится
- Перехватывать исключения в spin
- Логировать
- Все последующие вызовы методов — reject с `HARDWARE`

---

## Ограничения

1. **НЕ тянуть ROS-зависимости при импорте модуля.** Использовать `await import('rclnodejs')` внутри функции, не на верхнем уровне. Иначе тесты без ROS упадут.

2. **НЕ менять интерфейс RobotClient.** Методы должны точно соответствовать контракту из `ops/robot.mjs` (assertRobotClient должен проходить).

3. **НЕ трогать orchestrator.mjs, registry.mjs, mock_robot.mjs.** Интеграция только через фабрику `createRobot()`.

4. **НЕ реализовывать gripper через MoveIt.** Пока мок. Gripper — отдельный controller, добавим позже.

5. **НЕ делать retry внутри moveit_robot.** Retry — ответственность оркестратора (если решим добавить).

6. **НЕ блокировать event loop.** Все операции асинхронные, sleep через `setTimeout` в Promise.

---

## Пошаговый план

### Шаг 1: Скелет модуля
Создать `ops/moveit_robot.mjs` с:
- Dynamic import rclnodejs
- Функция `createMoveItRobot(options)` возвращающая Promise
- Заглушки методов, которые логируют в trace и сразу resolve

### Шаг 2: Инициализация ROS
- `rclnodejs.init()`
- Создание node
- Spin в фоне
- Обработка ошибок инициализации

### Шаг 3: Подписка на joint_states
- Подписка на `/joint_states`
- Сохранение последнего сообщения
- Таймаут 10 сек при старте

### Шаг 4: Action client MoveGroup
- Создание action client на `/move_action`
- Ожидание сервера (15 сек)
- Функция отправки goal

### Шаг 5: moveTo
- Формирование goal из position
- Отправка, ожидание результата
- Обработка кодов ошибок MoveIt
- Таймаут 30 сек

### Шаг 6: home
- Чтение позиции из конфига
- Вызов moveTo

### Шаг 7: destroy
- Корректное завершение

### Шаг 8: Интеграция с фабрикой
- В `ops/robot.mjs` заменить throw на вызов `createMoveItRobot()`
- Обработка ошибок инициализации (фолбэк на мок)

### Шаг 9: Тесты
- Unit-тесты с моком rclnodejs (проверка контракта)
- Интеграционный тест с реальным MoveIt (опционально, требует робота)

---

## Критерии готовности

- [ ] `ROBOT=moveit node server.mjs` запускается без ошибок (при работающем MoveIt)
- [ ] `ROBOT=moveit node server.mjs` фолбэчит на мок при недоступном ROS
- [ ] Заказ cappuccino исполняется: в trace видны moveTo → closeGripper → moveTo → openGripper → home
- [ ] Ошибка IK (недостижимая точка) → заказ в `failed` с причиной
- [ ] Таймаут движения → заказ в `failed` с `TIMEOUT`
- [ ] `destroy()` корректно завершает процесс (нет висящих таймеров)
- [ ] Тесты без ROS (`npm test`) проходят (rclnodejs не импортируется)
- [ ] `assertRobotClient()` проходит для moveit-робота

---

## Примеры данных

### Вход: moveTo для точки coffeeMachine
```json
{
  "x": 0.36,
  "y": 0.05,
  "z": -0.25,
  "qx": 0.0,
  "qy": 0.0,
  "qz": 0.0,
  "qw": 1.0
}
```

### Выход: MoveGroup.Goal (упрощённо)
```json
{
  "request": {
    "group_name": "left_arm",
    "workspace_parameters": {
      "header": { "frame_id": "openarm_left_base_link" },
      "min_corner": { "x": -1, "y": -1, "z": -1 },
      "max_corner": { "x": 1, "y": 1, "z": 1 }
    },
    "start_state": { "joint_state": { "name": [...], "position": [...] } },
    "goal_constraints": [{
      "position_constraints": [{
        "header": { "frame_id": "openarm_left_base_link" },
        "link_name": "openarm_left_ee_base_link",
        "target_point_offset": { "x": 0, "y": 0, "z": 0 },
        "constraint_region": {
          "primitives": [{ "type": 2, "dimensions": [0.001] }],
          "primitive_poses": [{
            "position": { "x": 0.36, "y": 0.05, "z": -0.25 },
            "orientation": { "x": 0, "y": 0, "z": 0, "w": 1 }
          }]
        }
      }],
      "orientation_constraints": [{
        "header": { "frame_id": "openarm_left_base_link" },
        "link_name": "openarm_left_ee_base_link",
        "orientation": { "x": 0, "y": 0, "z": 0, "w": 1 },
        "absolute_x_axis_tolerance": 0.01,
        "absolute_y_axis_tolerance": 0.01,
        "absolute_z_axis_tolerance": 0.01,
        "parameterization": 0
      }]
    }],
    "path_constraints": {},
    "num_planning_attempts": 5,
    "allowed_planning_time": 5.0,
    "max_velocity_scaling_factor": 0.5,
    "max_acceleration_scaling_factor": 0.5,
    "planner_id": "",
    "pipeline_id": ""
  },
  "planning_options": {
    "plan_only": false,
    "look_around": false,
    "replan": false
  }
}
```

### Выход: MoveGroup.Result (успех)
```json
{
  "error_code": { "val": 1 },
  "planning_time": 0.342,
  "trajectory": { ... }
}
```

### Выход: MoveGroup.Result (ошибка IK)
```json
{
  "error_code": { "val": -31 },
  "planning_time": 0.0,
  "trajectory": { ... }
}
```

---

## Ссылки на существующий код

- Пример MoveGroup action client: `app/js/demo-move.mjs` (функция `move()`)
- Контракт RobotClient: `ops/robot.mjs` (функция `assertRobotClient`)
- Мок-робот (для сравнения поведения): `ops/mock_robot.mjs`
- Координаты точек: `config/positions.json`
- Обработка ошибок в оркестраторе: `orchestrator.mjs` (функция `cook()`, catch блок)

---

## Что НЕ входит в эту итерацию

- Реальное управление gripper (пока мок)
- Retry при ошибке планирования
- Корректировка позиции по данным камеры (AprilTag)
- Две руки одновременно (только left_arm)
- Динамическое изменение скорости/ускорения
- Визуализация в RViz во время выполнения
