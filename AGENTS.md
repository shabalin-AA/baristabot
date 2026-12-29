# Этот проект

- окружение для ros2 настроено в distrobox ros2-humble
- src - директория для thirdparty кода, исходники приложения там не хранятся. просто такое название принято в сообществе ros и используется во всех туториалах
- app - директория для исходников именно этого проекта, для прикладного кода

## Окружение и сборка

### ROS 2 живёт только внутри distrobox

`ros2-humble` — это podman/distrobox-контейнер. На хосте ROS **не установлен**:

```bash
ls /opt/ros/humble          # на хосте: "Нет такого файла или каталога"
ls ~/.local/share/containers/storage/overlay   # "Отказано в доступе" без root
```

Практические следствия:
- любые `ros2 ...`, `colcon ...`, `source /opt/ros/humble/setup.bash` выполняются
  **внутри контейнера**, из корня проекта;
- проверить, что MoveIt поднят, можно только из контейнера (`ros2 action list`);
- в plan-режиме агент всё равно не соберёт проект: сборка и `ros2 run` —
  запрещённые категории команд из этого файла.

### Что лежит в src/ и почему его не видно поиску

`src/` перечислен в `.gitignore` наравне с `build/`, `install/` и `log/`.
Там лежат вендорные пакеты, которые определяют модель робота и симуляцию:

| Пакет | Что из него нужно знать |
| :--- | :--- |
| `openarm_description` | URDF/xacro, пресеты робота, топологии компонентов |
| `openarm_bimanual_moveit_config` | SRDF, кинематика, `moveit_controllers.yaml` |
| `openarm_mujoco` | MuJoCo-модели рук и постамента (`v2/pedestal/`) |
| `mujoco_ros2_control` | мост ros2_control ↔ MuJoCo, плагины |
| `openarm_ros2` | драйвер `openarm_hardware` |

Из-за `.gitignore` `glob` и поиск по умолчанию **пропускают `src/` целиком**.
Чтобы найти там файл, нужен явный аргумент `respect_git_ignore=false`
(или `grep -rn` по пути). Это самая частая причина «файла нет» в этом проекте.

### Сборка

Workspace — корень проекта (там же `build/`, `install/`, `log/`), отдельного
`ros_ws` нет. Сборка идёт из корня, изнутри контейнера:

```bash
colcon build --symlink-install                       # всё
colcon build --packages-select mtc_grasp_demo        # один C++ пакет
source install/setup.bash
```

`app/robot` — `ament_python`-пакет, `app/js` и `app/kiosk` — npm-проекты
(не ROS), они в `colcon` не участвуют.

### Скрипты запуска

| Скрипт | Назначение |
| :--- | :--- |
| `scripts/start-mujoco.sh` | поднимает `config/barista_scene.launch.py` (MuJoCo + ros2_control + move_group) |
| `scripts/start-rviz.sh` | move_group без RViz + RViz с `config/minimal.rviz` |
| `scripts/start-rviz-moveit.sh` | `openarm_bimanual_moveit_config demo.launch.py` (пресет-демо, не наша сцена) |
| `scripts/check-ros.sh` | проверка `/move_action`, `/joint_states`, числа нод и TF |
| `scripts/stop-all.sh`, `config/cleanup_ros.py` | завершение процессов |

⚠️ `scripts/setup-env.sh` **устарел**: он ставит ROS на хост и создаёт
workspace в `ros_ws/`, которого в проекте нет. Реальная настройка уже
выполнена, скрипт нужен только как справочник по списку deb-пакетов.

### Документация по подсистемам

- [`app/docs/cpp/mtc-humble.md`](app/docs/cpp/mtc-humble.md) — MoveIt Task
  Constructor на C++ для Humble: рабочий скелет, стадии, RViz, контроллеры.
- [`app/docs/cpp/openarm-v2-model.md`](app/docs/cpp/openarm-v2-model.md) —
  фактическая модель OpenArm v2: имена линков и суставов, группы и состояния
  SRDF, кинематическая цепочка и система координат.
- [`app/kiosk/config/README.md`](app/kiosk/config/README.md) — геометрия сцены
  бариста (стол, стакан) в системе координат `world`.
