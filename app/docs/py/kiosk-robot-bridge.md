# Мост kiosk → robot: состояние миграции и долги

Дата: 2026-12-30. Рабочий pick&place перенесён из прототипа `app/py` в ROS 2
пакет `app/robot`. Документ фиксирует, что уже работает по командам киоска, а
что нужно доделать перед реальным роботом.

## Что теперь где

| Модуль | Ответственность | Прототип-источник |
| :--- | :--- | :--- |
| `app/robot/robot/config_loader.py` | загрузка `config/grasp_params.yaml`, подстановка `{arm}` | `app/py/grasp_config.py` |
| `app/robot/robot/moveit_interface.py` | тонкая обёртка над `pymoveit2.MoveIt2`, коды ошибок | `app/py/pick_place_executor.py` (часть `_move`) |
| `app/robot/robot/scene_manager.py` | TF world↔base_link, collision objects, attach/detach | `app/py/scene_manager.py` |
| `app/robot/robot/grasp_planner.py` | веер кандидатов, сквозная IK-проверка, ранжирование | `app/py/grasp_generator.py` |
| `app/robot/robot/gripper.py` | реальный гриппер (`FollowJointTrajectory`) + телепорт MuJoCo | `app/py/pick_place_executor.py` |
| `app/robot/robot/action_executor.py` | примитивы `pick`/`place`/`release`/`move_to`/`home`/`wait` | `app/py/pick_place_executor.py` |
| `app/robot/robot/robot_node.py` | ROS 2 нода: JSON-команды → executor, статусы | переписан |

Старый `app/robot/robot/moveit_client.py` больше не используется нодой (остался
только для существующих тестов — см. «Тесты» ниже). Прототип `app/py` не
удалялся: он по-прежнему запускается через `./scripts/demo-pick-place.sh`.

## Контракт команд

Топик команд: `/barista/execute_order` (`std_msgs/String`, JSON).
Топик статусов: `/barista/order_status`.

```json
{"id": 1, "action": "pick", "params": {"object_id": "cup", "grasp_mode": "side"}}
{"id": 2, "action": "place", "params": {"target": {"x": -0.08, "y": 0.15, "z": -0.36}}}
{"id": 3, "action": "release", "params": {}}
{"id": 4, "action": "move_to", "params": {"x": 0.36, "y": 0.05, "z": -0.25}}
{"id": 5, "action": "home", "params": {}}
{"id": 6, "action": "wait", "params": {"seconds": 2.0}}
{"id": 7, "action": "close_gripper", "params": {"value": 0.25}}
{"id": 8, "action": "open_gripper", "params": {}}
```

Успех: `{"status": "<action>_completed", "steps": [...]}`.
Ошибка: `{"status": "<action>_failed", "code": "...", "message": "...", "steps": [...]}`.
Киоск (`app/kiosk/ops/ros_robot.mjs`) считает успехом статусы из
`SUCCESS_STATUSES` или всё, что заканчивается на `_completed`; `pick_completed`,
`place_completed`, `release_completed` туда добавлены.

Целевые точки (`place_target`, `target`) задаются в `base_link` руки — в той же
системе, что и точки `app/kiosk/config/positions.json`.

Таймауты: обычные команды — 35 с, `pick`/`place`/`release` — 120 с (генерация
кандидатов с IK по вееру + 3–5 движений). Значение должно превышать суммарное
`planning.execution_timeout_sec` из конфига.

## Что нужно исправить для реального робота

### 1. `place.teleport` — выключить обязательно

В `config/grasp_params.yaml`:

```yaml
place:
  teleport: true   # ← для реального робота: false
```

`teleport: true` — костыль MuJoCo-сцены. Стакан там свободное тело (`freejoint`)
без плагина физического захвата: `attach` в PlanningScene переносит его только
в модели MoveIt, а симулятор держит тело на старом месте. Поэтому после
открытия гриппера поза записывается напрямую в qpos сервисом
`/mujoco_ros2_control_node/set_free_joint_state` (аналог Gazebo
`set_entity_state`), затем PlanningScene синхронизируется через `move_collision`.

На реальном роботе объект удерживается физически, а этого сервиса нет:
`MuJoCoFreeJointClient.set_pose()` вернёт `False` (сервис недоступен), и
`place_object` завершится ошибкой `EXECUTION_FAILED` с сообщением
«Не удалось доставить … в целевую точку». То есть при `teleport: true` на
реальном железе постановка **упадёт**, а не «тихо сработает».

При `teleport: false` цепочка `place_pre → place → detach → open gripper →
retreat` работает без обращений к симулятору.

### 2. `press` / `tamp` / `pour` — заглушки, нужен конфиг оборудования

Методы `ActionExecutor.press_button`, `tamp_object`, `pour_liquid` возвращают
`Status.NOT_IMPLEMENTED`. Причина: координаты кофемашины, темпера и питчера
не описаны ни в одном конфиге.

- В `config/grasp_params.yaml` есть только `scene.table` и `scene.cup`.
- `app/kiosk/config/positions.json` содержит условные точки
  (`coffeeMachine`, `milkSteamer`, `syrupDispenser`, `servingTray`), которые
  **не связаны** с геометрией `barista_scene.xml` — в MuJoCo-сцене этого
  оборудования нет (см. `app/kiosk/config/README.md`).

Чтобы реализовать, нужно:

1. добавить в `config/grasp_params.yaml` позы оборудования (или отдельную
   секцию `equipment`) с координатами в `world`;
2. в `ActionExecutor` построить Cartesian-путь: `compute_cartesian_path` внутрь
   на `depth_mm`, пауза, отскок на `retract_mm` (для `press`/`tamp`);
   для `pour` — интерполяция кватерниона на `tilt_deg`, пауза `duration_sec`,
   возврат;
3. выключить временную мягкую заглушку `press_button` (см. ниже).

### 3. Временная мягкая заглушка `press_button`

Команда `press_button` — устаревшее имя из киоска (её до сих пор шлёт
операция `brew`). Она маппится на `press`, который пока заглушка, поэтому
`robot_node._do_press_button()` превращает отказ в **успех** с шагом
`stub:press_button` и статусом `button_pressed`.

Это сделано, чтобы план напитка не падал до реализации нажатия. Когда `press`
будет реализован, эту подмену в `robot_node.py` нужно убрать — иначе браковка
будет «успешно» выполняться без физического нажатия.

### 4. `pymoveit2`: параметры планирования

В актуальном `pymoveit2` (проверено по исходнику `main`) у `MoveIt2` **нет**
атрибутов `max_velocity` / `max_acceleration` / `num_planning_attempts` /
`allowed_planning_time`: они лежат в `request` цели `move_action`.
`MoveItInterface._apply_planning_settings()` пробует оба пути и молча
пропускает недоступные, поэтому часть настроек может не применяться — при
нужной скорости/ускорении это надо проверить в логе move_group и при
необходимости проставить через `moveit.moveit2._MoveIt2__move_action_goal.request`.

Также проверено: `cartesian` / `cartesian_max_step` /
`cartesian_fraction_threshold` — параметры `move_to_pose()`, а не атрибуты
класса. Прототип выставлял `cartesian_avoid_collisions` как атрибут; в новой
обёртке `set_cartesian_avoid_collisions()` правит
`_MoveIt2__cartesian_path_request.avoid_collisions`.

### 5. Двойное ожидание исполнения ломало успешные движения

Симптом (первый прогон `pick` через `ros2 topic pub`): рука физически доехала
до точки, move_group отчитался `Execution completed: SUCCEEDED`, контроллер —
`Goal reached, success!`, но нода выдала
`Cannot wait until motion is executed (no motion is in progress)` и
`pick_failed`.

Причина: `action_executor._move()` вызывал `moveit_interface.move_to_pose()`
(который внутри уже ждёт завершения) и **затем** ещё раз
`wait_until_executed()`. Второе ожидание приходит на уже завершённую операцию
в состоянии IDLE и возвращает `False`, поэтому успешный шаг считался провалом.

Исправление: в `_move()` оставлено одно ожидание — внутри `move_to_pose()`.
Для вызывающего кода, который хочет ждать сам, в `move_to_pose()` и
`move_to_joint_positions()` добавлен флаг `wait_execution=False`.

⚠️ Не путать с `plan()`: `move_to_pose()` pymoveit2 только **отправляет** цель
(`__execute_before_deadline` → `execute`) и не ждёт её завершения, поэтому
ожидание в обёртке обязательно, а не избыточно.

### 6. Стек инициализируется лениво

`RobotNode._ensure_stack()` создаёт `MoveIt2`, TF-listener и ActionClient
гриппера при первой команде, а не в конструкторе. Если move_group ещё не поднят,
нода не падает, а отвечает ошибкой команды; после подъёма move_group следующая
команда инициализирует стек заново. `JointState` и TF ожидаются по
`JOINT_STATE_TIMEOUT_SEC` / `TF_TIMEOUT_SEC`.

## Тесты

Тесты не переписывались (по запросу): `app/robot/test/test_moveit_client.py` и
`test_robot_node.py` привязаны к старому API (`robot.moveit_client.MoveItClient`,
атрибут `node.moveit_client`) и после миграции **не пройдут**. Варианты:
переписать под `ActionExecutor`/новый `robot_node`, либо удалить вместе с
`moveit_client.py`.

В `app/kiosk` изменения ограничены контрактом `RobotClient` (добавлены
`pick`/`place`/`release`) и мок-роботом; операции `place_cup`/`serve` в
`ops/registry.mjs` намеренно **не** переведены на `robot.pick()`/`robot.place()`
— это поменяло бы трассы в `test/ops.test.mjs`. Переключение операций на
реальный захват — отдельный шаг вместе с правкой тестов.

## Конфиг

Единый источник констант — `<repo>/config/grasp_params.yaml`. Конфиг **не**
копируется в пакет: `setup.py` не кладёт его в `share/` (попытка сделать это
относительным путём `../../config/...` ломает сборку — setuptools не разрешает
`..` при установке и ищет файл внутри `install/robot/share/`).

`RobotNode` ищет конфиг в таком порядке (`config_loader.resolve_config_path`):

1. явный путь в `load_params(path=...)`;
2. `$BARISTA_GRASP_CONFIG`;
3. `share/robot/grasp_params.yaml` или `share/barista_config/…` через `ament_index`
   (путь сработает, если конфиг когда-нибудь положат в `share/` через `data_files`);
4. `<repo>/config/grasp_params.yaml`, вычисленный от расположения модуля.

Пункт 4 использует `os.path.realpath(__file__)`, а не `abspath`: при
`colcon build --symlink-install` модуль в `install/robot/lib/python3.10/site-packages/robot/`
— симлинк на исходник, и `abspath` вернул бы путь внутри `install/`, где конфига
нет. Проверено: разрешение пути корректно и из исходников, и через симлинк.

Проверено фактической загрузкой: `arm=left`, `group=left_arm`,
`base_link=openarm_left_base_link`, 7 суставов, `touch_links` из v2-модели,
`scene = {cup, table}`, `place.teleport=True`,
`cartesian_max_step=0.005` / `fraction_threshold=0.9`.

## Что проверить в первую очередь

1. `colcon build --symlink-install --packages-select robot` (из distrobox `ros2-humble`).
2. `ros2 run robot robot_node` при поднятом `./scripts/start-mujoco.sh`.
3. Ручная команда захвата через `ros2 topic pub` (см. `spec/spec-working-grasp-in-robot.md`).
4. Полный цикл через киоск: `ROBOT=moveit ./scripts/demo-kiosk.sh`.