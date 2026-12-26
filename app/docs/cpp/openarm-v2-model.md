# Фактическая модель OpenArm v2 в этом проекте

Справочник по тому, что реально описано в SRDF/URDF, которые использует
`config/barista_scene.launch.py` (пресет `v2/default_bimanual`). Всё это
нужно, чтобы не угадывать имена линков и суставов в C++/Python-коде.

> ⚠️ Корневой файл `gripper-spec.md` в корне репозитория описывает **другую**
> модель (имена из v1) и не реализован. Не используйте его как источник имён.

## 1. Откуда берётся описание

`config/barista_scene.launch.py` собирает описание так:

```python
MoveItConfigsBuilder("openarm", package_name="openarm_bimanual_moveit_config")
  .robot_description(file_path=".../openarm_description/urdf/openarm.urdf.xacro",
                     mappings={"robot_preset": "v2/default_bimanual", ...})
  .robot_description_semantic(file_path="config/openarm_v2.0/openarm_bimanual.srdf")
```

Ключевые файлы (`src/` под `.gitignore`, см. `AGENTS.md`):

| Файл | Что содержит |
| :--- | :--- |
| `src/openarm_description/presets/v2/default_bimanual.yaml` | пресет: состав, отражения, смещения |
| `src/openarm_description/assets/robot/openarm_v2.0/urdf/example/v2.urdf` | готовый (не пресетный) URDF v2, 1104 строки |
| `src/openarm_description/assets/arm/openarm_v2.0/config/struct/reference_points.yaml` | точка крепления руки к корпусу |
| `src/openarm_ros2/openarm_bimanual_moveit_config/config/openarm_v2.0/openarm_bimanual.srdf` | группы, состояния, `disable_collisions` |

URDF `v2.urdf` — **эталонный пример** для ручной сверки имён; фактическое
описание в рантайме генерируется xacro из пресета. Имена там совпадают.

## 2. Система координат и кинематическая цепочка

Корневой линк URDF — `world`. От него всё раскладывается:

```
world
└── openarm_body_link0                 (корпус, fixed, xyz="0 0 0")
    ├── left_arm_mount_point:  xyz = (0.0, +0.030, 0.697)
    └── openarm_left_base_link          (отражение по Y: y = -1)
        └── openarm_left_link1          joint1: xyz = (0, +0.0625, 0), axis (0 1 0)
            └── openarm_left_link2      joint2: xyz = (0, +0.060, 0),  axis (-1 0 0)
                └── openarm_left_link3  joint3: xyz = (0, 0, -0.06625), axis (0 0 -1)
                    └── openarm_left_link4  joint4: xyz = (0, 0, -0.15375), axis (0 -1 0)
                        └── openarm_left_link5  joint5: xyz = (0, 0, -0.0955),  axis (0 0 -1)
                            └── openarm_left_link6  joint6: xyz = (0, 0, -0.1205), axis (0 -1 0)
                                └── openarm_left_ee_base_link  (joint7, xyz = 0)
```

Важные следствия:

- `openarm_left_base_link` находится в `world` на высоте **z = 0.697**,
  смещён по **y = +0.030**. Это официальная точка
  `left_arm_mount_point` из `reference_points.yaml`.
- Right-рука симметрична: `y = -0.030`, отражение по Y не применяется
  (`reflect: x=1, y=1, z=1`), у левой — `y=-1`.
- В MuJoCo та же цепочка: `pedestal/assembly.xml` → `frame pos="0 0 0.697"`
  → `bimanual/assembly.xml` → `body name="openarm_left_base_link" pos="0 0.03 0"`.
- Фрейм `world` публикует `robot_state_publisher` из URDF. Отдельного
  `static_transform_publisher` для `world` в проекте нет — проверив, что
  `mujoco_ros2_control` его тоже не создаёт.

## 3. Группы и состояния в SRDF v2

Группы (`openarm_bimanual.srdf`):

| Группа | Состав |
| :--- | :--- |
| `left_arm` | `openarm_left_joint1` … `joint7` |
| `right_arm` | `openarm_right_joint1` … `joint7` |
| `left_gripper` | `openarm_left_finger_joint1` |
| `right_gripper` | `openarm_right_finger_joint1` |

Именованные состояния (`group_state`):

| Группа | Состояния |
| :--- | :--- |
| `left_arm` | `home` (все нули), `hands_up` (joint4 = 1.5) |
| `right_arm` | `home`, `hands_up` |
| `left_gripper` | **нет** |
| `right_gripper` | **нет** |

🔴 **У `left_gripper` в v2 нет состояний `open` / `close`.** В v1 они были
(`open` = 0.044, `half_closed` = 0.022, `closed` = 0). Поэтому `MoveTo`
со `setGoal("open")` для gripper в v2 не сработает — пальцы двигаются
только через `FollowJointTrajectory` (см. [`mtc-humble.md`](mtc-humble.md)).

End-effector'ы:

```xml
<end_effector name="left_ee"  parent_link="openarm_left_ee_base_link" group="left_gripper"/>
<end_effector name="right_ee" parent_link="openarm_right_ee_base_link" group="right_gripper"/>
```

Пассивные суставы: `openarm_left_finger_joint2`, `openarm_right_finger_joint2`.

## 4. Имена линков кисти — главная ловушка

В v2 gripper — компонент `pinch_gripper`, у него три линка
(`end_effector/pinch_gripper/config/struct/topology.yaml`):

| v2 (актуально) | v1 (устарело) |
| :--- | :--- |
| `openarm_left_ee_base_link` | `openarm_left_hand` |
| `openarm_left_ee_link1` | `openarm_left_left_finger` |
| `openarm_left_ee_link2` | `openarm_left_right_finger` |

`gripper-spec.md` и `app/py/demo-pick.py` используют **v1**-имена
(`openarm_left_hand`, `openarm_left_left_finger`, `openarm_left_right_finger`)
в `touch_links`. Для v2 они не существуют — так `attachObject` молча не
получит нужного списка.

## 5. Суставы пальцев

`openarm_left_finger_joint1` (и `right`) — **revolute**, не prismatic:

```xml
<origin rpy="0 0 0" xyz="-0.00143 -0.018 -0.068"/>
<parent link="openarm_left_ee_base_link"/>
<child link="openarm_left_ee_link1"/>
<axis xyz="-1 0 0"/>
<limit effort="7" lower="0" upper="0.7854" velocity="5"/>
```

- Диапазон: **0 … 0.7854 рад** (0 … 45°). В `demo-pick.py` значения 0.75 / 0.25
  укладываются в диапазон, но интерпретируются как радианы, а не метры.
- `finger_joint2` — mimic `joint1` с `multiplier=1`, поэтому в команды
  отправляется только `finger_joint1`.
- Пальцы висят на `z = -0.068` от `openarm_left_ee_base_link`, то есть в
  «нулевой» конфигурации направлены **вниз по −Z** кадра `ee_base_link`.

## 6. Ориентация кисти при сборке

В пресете `default_bimanual.yaml` end-effector подключён к руке так:

```yaml
primary_arm_end_effector:
  connection:
    parent_reference_point: ee_mount_point
    origin: {x: 0, y: 0, z: 0, roll: 0, pitch: 1.5707963267948966, yaw: 0}
```

`ee_mount_point` руки — это `link7` со смещением `x = 0.0205` и
`outward_axis: +x`. То есть кадр `ee_base_link` повёрнут на **+90° вокруг Y**
относительно последнего звена, а пальцы смещены по X. При подборе целевой
ориентации кисти (`grasp_rpy`) это надо учитывать: «пальцы вниз в world»
не равно «нулевая ориентация ee».

## 7. Ограничения суставов руки (v2)

Из `v2.urdf`, для `openarm_left_*`:

| Сустав | lower | upper | velocity |
| :--- | :--- | :--- | :--- |
| joint1 | -3.4907 | 1.3963 | 16.755 |
| joint2 | -3.3161 | 0.17453 | 16.755 |
| joint3 | -1.5708 | 1.5708 | 5.4454 |
| joint4 | 0 | 2.4435 | 5.4454 |
| joint5 | -1.5708 | 1.5708 | 20.944 |
| joint6 | -0.7854 | 0.7854 | 20.944 |
| joint7 | -1.5708 | 1.5708 | 20.944 |

`joint2` ограничен **сверху** значением 0.17453 рад — вверх рука не уходит.
`joint4` начинается с нуля. Это заметно при подборе поз захвата: часть
«красивых» IK-решений отсечётся по лимитам.

## 8. Коллизии в SRDF

`disable_collisions` перечисляет только **Adjacent**-пары вдоль кинематической
цепочки плюс три `Always`-пары вокруг ZED-камеры. Коллизий между пальцами
(`ee_link1` ↔ `ee_link2`) и между рукой и стаканом там **нет** — значит их
придётся разрешать в рантайме через `ModifyPlanningScene::allowCollisions`
(см. [`mtc-humble.md`](mtc-humble.md), раздел 8).

## 9. Контроллеры

Из `openarm_bimanual_moveit_config/config/openarm_v2.0/moveit_controllers.yaml`
(`moveit_simple_controller_manager`):

| Контроллер | Тип | Суставы |
| :--- | :--- | :--- |
| `left_joint_trajectory_controller` | FollowJointTrajectory | `openarm_left_joint1..7` |
| `right_joint_trajectory_controller` | FollowJointTrajectory | `openarm_right_joint1..7` |
| `left_gripper_controller` | FollowJointTrajectory | `openarm_left_finger_joint1` |
| `right_gripper_controller` | FollowJointTrajectory | `openarm_right_finger_joint1` |

Все эти контроллеры спавнятся в `config/barista_scene.launch.py`. Полные имена
action'ов — в [`mtc-humble.md`](mtc-humble.md), раздел 6.
