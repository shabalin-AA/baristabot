# Архитектурная спецификация: Миграция функциональности захвата в пакет `app/robot`

## 1. Цель и принципы
Перенести проверенную логику захвата и манипуляции из прототипных скриптов `app/py` в основной ROS 2-пакет `app/robot`, сделав его **единственным источником истины** для управления роботом.

**Ключевые принципы:**
1. **Никаких хаков с `sys.path`**: Все импорты должны быть нативными для ROS 2-пакета.
2. **Чистое разделение ответственности (SoC)**: Конфигурация, планирование, исполнение и сетевое взаимодействие (ROS 2) должны быть в разных модулях.
3. **Замена моков на реальную физику**: Методы `press_button`, `tamp` и другие должны быть реализованы как реальные Cartesian-примитивы, а не заглушки.
4. **Расширяемость**: Архитектура должна позволять легко добавить новые примитивы (например, `open_door`) без переписывания ядра.

---

## 2. Целевая структура пакета `app/robot`

После миграции структура пакета должна выглядеть следующим образом:

```text
app/robot/
├── package.xml                 # Добавить зависимости: pymoveit2, tf2_ros, geometry_msgs, moveit_msgs
├── setup.py                    # Точка входа: robot_node = robot.robot_node:main
├── config/
│   └── grasp_params.yaml       # Перенести из корня или app/py/config (единый конфиг для робота)
├── robot/
│   ├── __init__.py
│   ├── config_loader.py        # Загрузка и валидация grasp_params.yaml через ament_index
│   ├── moveit_interface.py     # Тонкая обертка над pymoveit2.MoveIt2 (бывший moveit_client.py)
│   ├── scene_manager.py        # Управление Planning Scene (добавление, attach, detach, TF)
│   ├── grasp_planner.py        # Генерация кандидатов, IK-проверка, ранжирование (бывший grasp_generator)
│   ├── action_executor.py      # Высокоуровневые примитивы: pick, place, press, tamp, pour (бывший pick_place_executor)
│   └── robot_node.py           # ROS 2 нода: подписка на JSON-команды, диспетчеризация в action_executor, публикация статуса
└── test/                       # Юнит-тесты для примитивов (опционально, но рекомендуется)
```

---

## 3. Декомпозиция модулей и их ответственность

### 3.1. `config_loader.py`
- **Задача**: Загружать `grasp_params.yaml`, разрешать подстановки `{arm}` и предоставлять типизированный объект конфигурации (dataclasses).
- **Требование**: Использовать `ament_index_python.get_package_share_directory('robot')` для нахождения файла `config/grasp_params.yaml`, чтобы избежать хардкода абсолютных путей.

### 3.2. `moveit_interface.py`
- **Задача**: Предоставлять базовый, низкоуровневый доступ к API `pymoveit2`.
- **Ответственность**: Инициализация `MoveIt2`, управление скоростью/ускорением, базовые методы `move_to_pose`, `move_to_joint_positions`, `wait_for_joint_state`, `get_last_execution_error_code`.
- **Запрещено**: Здесь не должно быть логики захвата, генерации поз или работы с гриппером. Только чистая кинематика.

### 3.3. `scene_manager.py`
- **Задача**: Синхронизация физического мира и мира планировщика.
- **Ответственность**: 
  - Преобразование координат через `tf2_ros` (`to_base`, `to_world`).
  - Добавление/удаление объектов коллизий (`add_box`, `add_cylinder`, `add_mesh`).
  - Методы `attach_object` и `detach_object` с корректным указанием `touch_links`.
  - Метод `sync()` для ожидания применения изменений в `move_group`.

### 3.4. `grasp_planner.py`
- **Задача**: Математический расчет и валидация поз захвата.
- **Ответственность**:
  - Классы данных `ObjectSpec`, `GraspCandidate`, `Waypoint`.
  - Генерация веера кандидатов (боковой/верхний захват с вариациями yaw/height).
  - Прямой вызов сервиса `compute_ik` (с `avoid_collisions=False` для точки grasp) и проверка непрерывности траектории суставов.
  - Ранжирование кандидатов по стоимости (отклонение от курса + расстояние в пространстве суставов).

### 3.5. `action_executor.py` (Новое ядро)
- **Задача**: Реализация атомарных бизнес-примитивов, запрошенных Kiosk.
- **Ответственность**: Оркестрация вызовов `scene_manager`, `grasp_planner` и `moveit_interface`.
- **Методы**:
  - `pick_object(spec)`: pre-grasp → cartesian grasp → attach → close_gripper → lift.
  - `place_object(spec, target)`: approach → cartesian place → detach → open_gripper → retreat.
  - `press_button(pose, depth_mm, retract_mm)`: вычисление нормали → cartesian path внутрь → пауза → cartesian path назад.
  - `tamp_object(pose, depth_mm)`: аналогично press, но с большим ходом и, возможно, эмуляцией контроля усилия.
  - `pour_liquid(pose, tilt_deg, duration)`: интерполяция кватерниона для наклона → пауза → возврат.
- **Возврат**: Структурированный объект `Result` (статус, сообщение, код ошибки, выполненные шаги), как в оригинальной демке.

### 3.6. `robot_node.py`
- **Задача**: Точка входа ROS 2 и мост к Node.js.
- **Ответственность**:
  - Инициализация `rclpy`, `MultiThreadedExecutor`, `ReentrantCallbackGroup`.
  - Создание экземпляров `config_loader`, `moveit_interface`, `scene_manager`, `grasp_planner`, `action_executor`.
  - Подписка на `/barista/execute_order` (тип `std_msgs/String`).
  - Парсинг JSON, блокировка конкурентных вызовов через `threading.Lock`.
  - Диспетчеризация: `if action == "pick": result = executor.pick_object(...)`.
  - Публикация результата в `/barista/order_status`.

---

## 4. Поток выполнения команды (Command Flow)

Пример прохождения команды `pick` (Взять стакан):

1. **Node.js** публикует JSON: `{"id": 1, "action": "pick", "params": {"object_id": "cup", "grasp_mode": "side"}}` в топик `/barista/execute_order`.
2. **`robot_node.py`** получает сообщение, захватывает `threading.Lock`.
3. **`robot_node.py`** извлекает `object_id="cup"` из конфига через `config_loader`, формирует `ObjectSpec`.
4. **`robot_node.py`** вызывает `action_executor.pick_object(spec)`.
5. **`action_executor`**:
   - Вызывает `scene_manager.add_from_config("cup")` и `"table"`.
   - Вызывает `grasp_planner.generate(spec)` → получает список `GraspCandidate`.
   - Фильтрует кандидатов, выбирает лучший (`grasp_planner.best()`).
   - Отправляет команду `moveit_interface.move_to_pose` (pre-grasp).
   - Отправляет команду `moveit_interface.move_to_pose` (grasp, cartesian=True).
   - Вызывает `scene_manager.attach_object("cup")`.
   - Вызывает `moveit_interface.close_gripper()` (реальный ActionClient к контроллеру).
   - Вызывает `moveit_interface.move_to_pose` (lift, cartesian=True).
6. **`action_executor`** возвращает `Result(ok=True, steps=["gripper:open", "pre_grasp", "grasp", "gripper:close", "lift"])`.
7. **`robot_node.py`** освобождает `threading.Lock` и публикует `{"id": 1, "status": "pick_completed", "action": "pick"}` в `/barista/order_status`.

---

## 5. Приблизительный набор команд (надо уточнить итоговый минимальный набор по ходу разработки + синхронизировать с тем что есть в app/kiosk)
pick
object_id, grasp_mode (side/top)
Взять объект: pre-grasp → grasp → attach → lift

place
object_id, target_pose
Поставить объект: approach → detach → release

move_to
target_pose
Переместить кисть в позу (без захвата)

press
button_pose, depth_mm, retract_mm
Нажать кнопку: cartesian path внутрь → пауза → отскок

pour
pitcher_pose, tilt_deg, duration_sec
Налить: наклон → пауза → возврат

tamp
tamper_pose, depth_mm, force_limit
Темпировать: cartesian вниз с контролем усилия → отскок

wait
duration_sec
Пауза (для дозирования, ожидания готовности)

home
Вернуться в исходное положение
	
---

## 6. Критерии приемки для ИИ-агента (Checklist)

Перед завершением работы агент должен проверить выполнение следующих условий:

- [ ] **Отсутствие `sys.path` хаков**: Все импорты внутри `app/robot` используют относительные или абсолютные импорты пакета `robot` (например, `from robot.grasp_planner import ...`).
- [ ] **Конфигурация**: `grasp_params.yaml` загружается динамически через `ament_index`, без жестких путей вида `/home/user/...`.
- [ ] **Удаление моков**: В `action_executor.py` (или `moveit_interface.py`) методы `close_gripper`, `open_gripper`, `press_button` реализованы через реальные ROS 2 Action Clients или Cartesian-планирование, а не через `logger.info("мок")`.
- [ ] **Обработка ошибок**: Каждый примитив возвращает структурированный результат. `robot_node.py` корректно ловит исключения и публикует статус `error` с кодом и сообщением.
- [ ] **Блокировка**: Использование `threading.Lock` в `robot_node.py` гарантирует, что две команды не могут выполняться одновременно.
- [ ] **Зависимости**: `package.xml` обновлен и содержит `<exec_depend>pymoveit2</exec_depend>`, `<exec_depend>tf2_ros</exec_depend>`, `<exec_depend>moveit_msgs</exec_depend>`.
- [ ] **Чистота кода**: Все перенесенные классы и методы имеют Type Hints и Docstrings на русском языке, описывающие входные параметры и возвращаемые значения.

---

## 7. Инструкция для ИИ-агента по выполнению

1. **Шаг 1**: Создать новую структуру файлов в `app/robot/robot/` согласно п. 2.
2. **Шаг 2**: Перенести код из `app/py` в соответствующие модули, адаптировав импорты и убрав специфичные для скриптов конструкции (например, `argparse` из библиотечных модулей).
3. **Шаг 3**: Реализовать недостающие примитивы (`press_button`, `tamp`) в `action_executor.py` на основе Cartesian-планирования (`compute_cartesian_path`).
4. **Шаг 4**: Переписать `robot_node.py`, чтобы он использовал новый `action_executor` вместо старого `moveit_client`.
5. **Шаг 5**: Обновить `package.xml` и `setup.py`.
6. **Шаг 6**: Удалить устаревшие файлы из `app/py` (или перенести их в `app/py/legacy/` как архив).
