# Спецификация: Миграция на `moveit_py` и MoveIt Task Constructor

> ⚠️ **Документ не реализован и содержит устаревшие имена.**
>
> Эта спецификация написана для OpenArm **v1** и на практике не выполнялась:
> файлов `app/py/mtc_pick_pipeline.py`, `app/py/demo_pick_mtc.py` и
> `app/py/config/grasp_params.yaml` в репозитории нет.
>
> Что в ней не совпадает с текущей моделью (v2, пресет `v2/default_bimanual`):
>
> | В спецификации | Реально в v2 |
> | :--- | :--- |
> | `openarm_left_hand` | `openarm_left_ee_base_link` |
> | `openarm_left_left_finger` / `openarm_left_right_finger` | `openarm_left_ee_link1` / `openarm_left_ee_link2` |
> | `grasp.joint_name_template: openarm_{arm}_finger_joint1` как prismatic, `open_position: 0.75` / `closed_position: 0.25` «метры» | revolute, диапазон 0 … 0.7854 **рад** |
> | состояний `open` / `close` для gripper | в SRDF v2 их нет |
> | `tcp_offset_x: 0.148`, `quaternion: [0, -0.698, 0, 0.716]` | не подтверждены для v2 и сцены |
>
> Актуальные факты по модели — в [`app/docs/cpp/openarm-v2-model.md`](app/docs/cpp/openarm-v2-model.md),
> по MoveIt Task Constructor — в [`app/docs/cpp/mtc-humble.md`](app/docs/cpp/mtc-humble.md),
> по геометрии сцены — в [`app/kiosk/config/README.md`](app/kiosk/config/README.md).
>
> Документ оставлен как исторический: структура «генератор → IK → connect →
> attach → lift» для v2 подходит, но конкретные имена и числа надо брать из
> перечисленных документов.

## 1. Цель
Заменить скрипт `app/py/demo-pick.py` на модульную реализацию захвата стакана через `moveit_py` и MoveIt Task Constructor (MTC) с автоматической генерацией и перебором кандидатных поз захвата.

## 2. Окружение (жёстко зафиксировано)
| Параметр | Значение |
| :--- | :--- |
| OS | Ubuntu 22.04 |
| ROS 2 Distro | **Humble** |
| Python | 3.10 |
| MoveIt | `ros-humble-moveit` |
| MTC | `ros-humble-moveit-task-constructor` |
| Python API | **`moveit_py`** (официальный Python-биндинг MoveIt 2) |
| Симуляция | MuJoCo + RViz (уже настроено) |
| Пакетные зависимости | `pyyaml` |

## 3. Файловая структура
Все новые и изменённые файлы:

```
app/py/
├── legacy/
│   └── demo-pick.py              # переносим старый скрипт сюда
├── config/
│   └── grasp_params.yaml         # параметры захвата
├── mtc_pick_pipeline.py          # ядро: класс MTC-конвейера
└── demo_pick_mtc.py              # точка входа (заменяет demo-pick.py)
```

Старый файл `app/py/demo-pick.py` **удаляется** из корня `app/py/` и переносится в `app/py/legacy/demo-pick.py`.

## 4. Конфигурация (`app/py/config/grasp_params.yaml`)
Структура файла — строго такая, без отступлений:

```yaml
arm: "left"

cup:
  radius: 0.04
  height: 0.10
  # Начальные координаты в world frame (fallback, если нет TF)
  default_position: [0.40, 0.40, 0.45]

table:
  position: [0.45, 0.0, 0.36]
  size: [0.82, 1.10, 0.08]

gripper:
  open_position: 0.75
  closed_position: 0.25
  joint_name_template: "openarm_{arm}_finger_joint1"
  action_name_template: "/{arm}_gripper_controller/follow_joint_trajectory"

grasp:
  # Ориентация gripper'а (x, y, z, w) — уже подтверждена в RViz
  quaternion: [0.0, -0.698, 0.0, 0.716]
  # Смещение от ee_base_link до центра стакана по оси подхода
  tcp_offset_x: 0.148
  # Высота захвата как доля от высоты стакана (0.4 = 40% высоты)
  height_ratio: 0.4
  # Подъём после захвата (метры)
  lift_height: 0.15

approach:
  # Дистанция pre-grasp от grasp-позиции (метры)
  pre_grasp_distance: 0.07
  # Вариации угла подхода (Yaw) в радианах для генерации кандидатных поз
  yaw_offsets: [-0.15, -0.07, 0.0, 0.07, 0.15]
  # Вариации высоты захвата (метры) относительно базовой
  height_offsets: [-0.01, 0.0, 0.01]

planning:
  max_velocity: 0.3
  max_acceleration: 0.3
  cartesian_step: 0.005
  cartesian_jump_threshold: 0.0
```

## 5. Архитектура кода

### 5.1. Модуль `mtc_pick_pipeline.py`

Содержит **ровно один** класс `PickPipeline` со следующей сигнатурой:

```python
class PickPipeline:
    def __init__(self, node: rclpy.node.Node, config: dict):
        """
        Инициализирует moveit_py.MoveItPy, создаёт MTC Task.
        """

    def build_task(self, cup_pose: PoseStamped) -> Task:
        """
        Строит и возвращает сконфигурированный MTC Task.
        НЕ выполняет его.
        """

    def execute(self) -> bool:
        """
        Выполняет построенный task. Возвращает True при успехе.
        """

    def open_gripper(self) -> bool:
        """Отправляет команду gripper'у на открытие."""

    def close_gripper(self) -> bool:
        """Отправляет команду gripper'у на закрытие."""
```

### 5.2. Модуль `demo_pick_mtc.py`

Точка входа. Содержит функцию `main() -> int`, которая:
1. Инициализирует `rclpy`.
2. Создаёт ROS 2 ноду `barista_pick_mtc`.
3. Загружает `config/grasp_params.yaml` через `pyyaml`.
4. Создаёт `TransformListener` для получения актуальной позы стакана (с fallback на `default_position` из конфига, если TF нет).
5. Создаёт экземпляр `PickPipeline`.
6. Вызывает `open_gripper()`.
7. Вызывает `build_task()` с текущей позой стакана.
8. Вызывает `execute()`.
9. При успехе выводит `🎉 Готово!`, при неудаче — `❌ Захват не удался` и возвращает код `1`.
10. Корректно завершает ноду и executor.

## 6. MTC Pipeline — точная последовательность стадий

Стадии добавляются в `Task` строго в этом порядке. Никаких других стадий не допускается.

| № | Стадия MTC | Тип | Назначение |
| :---: | :--- | :--- | :--- |
| 1 | `CurrentState` | Встроенная | Захват текущего состояния робота из `/joint_states`. |
| 2 | `GenerateGraspPoses` | **Кастомный генератор** | Генерирует N кандидатных поз захвата (см. п. 6.1). |
| 3 | `ComputeIK` | Встроенная | Фильтрует позы по решаемости обратной кинематики. |
| 4 | `Approach` | `Connect` (Cartesian) | Прямолинейный подход из pre-grasp в grasp. |
| 5 | `AttachCup` | `ModifyPlanningScene` | Добавляет `cup` в сцену и прикрепляет к `ee_link`. |
| 6 | `Lift` | `Connect` (Cartesian) | Подъём стакана строго вверх по оси Z. |

### 6.1. Генератор `GenerateGraspPoses` — точная логика

Для каждой комбинации из `yaw_offsets` × `height_offsets` (всего 5 × 3 = **15 кандидатных поз**) генератор создаёт `PoseStamped` в `BASE_LINK`:

```
base_x = cup_x - tcp_offset_x
base_y = cup_y
base_z = cup_z + cup_height * height_ratio

Для каждой пары (yaw_offset, height_offset):
    position = (base_x, base_y, base_z + height_offset)
    orientation = базовый кватернион, повёрнутый на yaw_offset вокруг оси Z
    → добавить в список кандидатов
```

Для поворота кватерниона использовать `tf_transformations.quaternion_multiply`.

### 6.2. Стадия `AttachCup` — точные параметры

```python
attach_object = AttachObject("cup")
attach_object.object.name = "cup"
attach_object.object.frame_id = BASE_LINK
attach_object.link_name = EE_LINK  # "openarm_left_ee_base_link"
attach_object.touch_links = [
    "openarm_left_ee_base_link",
    "openarm_left_hand",
    "openarm_left_left_finger",
    "openarm_left_right_finger",
]
```

Перед `AttachCup` в сцену должен быть добавлен collision-объект `cup` (цилиндр) и `table` (бокс) — это делает отдельная вспомогательная функция `setup_planning_scene()` внутри `PickPipeline.__init__`.

## 7. Управление гриппером

Используется **только** подход через `ActionClient` к `FollowJointTrajectory` — точно так же, как в текущем `demo-pick.py`. Никаких MTC-стадий для гриппера не создаётся.

- Команда `open_gripper()` вызывается **до** `execute()`.
- Команда `close_gripper()` вызывается **внутри** `execute()` сразу после успешного выполнения стадии `AttachCup`. Для этого в `PickPipeline` регистрируется callback на завершение стадии `AttachCup`, либо (проще) `close_gripper()` вызывается сразу после `execute()` — так как к этому моменту стакан уже прикреплён к сцене.

Выбираем **второй вариант** (проще): `close_gripper()` вызывается в `demo_pick_mtc.py` сразу после успешного `execute()`.

## 8. Имена фреймов и линков (жёстко)

```
WORLD_FRAME = "world"
BASE_LINK   = "openarm_left_base_link"
EE_LINK     = "openarm_left_ee_base_link"
GROUP       = "left_arm"
JOINTS      = ["openarm_left_joint1", ..., "openarm_left_joint7"]
```

Значения берутся из конфига (`arm: "left"`), шаблоны имён — из `gripper.joint_name_template` и аналогичных.

## 9. Пошаговый план реализации (без вариантов)

1. **Шаг 1.** Создать `app/py/config/grasp_params.yaml` с содержимым из п. 4.
2. **Шаг 2.** Создать `app/py/mtc_pick_pipeline.py` с классом `PickPipeline` (п. 5.1, п. 6).
3. **Шаг 3.** Создать `app/py/demo_pick_mtc.py` (п. 5.2).
4. **Шаг 4.** Перенести `app/py/demo-pick.py` → `app/py/legacy/demo-pick.py`.
5. **Шаг 5.** Запустить `demo_pick_mtc.py` в симуляции. Убедиться, что стакан захвачен и поднят.
6. **Шаг 6.** Вручную сместить стакан в MuJoCo на 10 см по X. Запустить скрипт снова. Убедиться, что захват успешен без изменения кода.

## 10. Критерии приёмки

- [ ] Файл `app/py/demo-pick.py` отсутствует; его копия лежит в `app/py/legacy/demo-pick.py`.
- [ ] `app/py/demo_pick_mtc.py` выполняется от начала до конца без ошибок.
- [ ] В RViz в панели **Motion Planning Tasks** видны все 6 стадий, а также список сгенерированных кандидатных поз (не менее 15).
- [ ] При искусственной блокировке основной позы захвата (добавить временный collision-объект на пути) MTC автоматически выбирает и выполняет альтернативную позу из списка кандидатов.
- [ ] После `execute()` объект `cup` движется вместе с `ee_link` при подъёме (проверяется визуально в RViz).
- [ ] Все "магические числа" вынесены в `grasp_params.yaml`; в `.py`-файлах нет захардкоженных координат, кватернионов и смещений.

## 11. Риски и решения (без вариантов — только выбранные)

| Риск | Решение |
| :--- | :--- |
| `moveit_py` в Humble имеет менее полную документацию, чем в Jazzy | Использовать C++-туториалы [moveit2_tutorials](https://moveit.picknik.ai/main/doc/examples/moveit_task_constructor/moveit_task_controller.html) как референс и адаптировать синтаксис под Python. |
| MTC "молчит" при ошибках планирования | В начале `demo_pick_mtc.py` установить `rclpy.logging.set_logger_level('moveit_py', DEBUG)` и включить визуализацию MTC в RViz. |
| Коллизии между пальцами и стаканом после `attach` | В стадии `AttachCup` строго указать все `touch_links` из п. 6.2 — MoveIt будет игнорировать коллизии между этими линками и объектом `cup`. |
| TF стакана отсутствует в симуляции | В `demo_pick_mtc.py` использовать `default_position` из YAML как fallback, если `tf_buffer.lookup_transform` для стакана возвращает ошибку. |

## 12. Запрещено (Anti-patterns)

- ❌ Хардкодить координаты, кватернионы или смещения в `.py`-файлах.
- ❌ Создавать MTC-стадии для управления гриппером.
- ❌ Использовать `pymoveit2` — только `moveit_py`.
- ❌ Оставлять `demo-pick.py` в корне `app/py/`.
- ❌ Добавлять в MTC-конвейер стадии, не перечисленные в п. 6.
- ❌ Использовать `print()` для логирования — только `node.get_logger().info/warn/error`.
