# MoveIt Task Constructor на C++ для ROS 2 Humble

Краткая выжимка всего, что нужно, чтобы написать собственную MTC-дему в этом
репозитории. Опирается на [туториал MoveIt для Humble][mtc-tutorial]; то, что
в туториале есть `panda`, адаптировано под OpenArm v2 (см.
[`openarm-v2-model.md`](openarm-v2-model.md)).

[mtc-tutorial]: https://moveit.picknik.ai/humble/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html

## 1. Зависимости пакета

`package.xml`:

```xml
<build_type>ament_cmake</build_type>
<depend>moveit_task_constructor_core</depend>
<depend>moveit_core</depend>
<depend>moveit_ros_planning_interface</depend>  <!-- PlanningSceneInterface -->
<depend>moveit_msgs</depend>
<depend>control_msgs</depend>                  <!-- FollowJointTrajectory -->
<depend>tf2_ros</depend>
<depend>rclcpp</depend>
```

`CMakeLists.txt`:

```cmake
find_package(ament_cmake REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
...
ament_target_dependencies(mtc_node
  moveit_task_constructor_core moveit_core moveit_ros_planning_interface rclcpp)
```

Пакет называется `moveit_task_constructor_core`, а заголовки раскладываются
в `moveit/task_constructor/...`:

```cpp
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
namespace mtc = moveit::task_constructor;
```

## 2. Скелет ноды

```cpp
class MTCTaskNode {
public:
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();
  void doTask();
  void setupPlanningScene();
private:
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);  // важно: параметры MoveIt
  auto mtc_node = std::make_shared<MTCTaskNode>(options);

  rclcpp::executors::MultiThreadedExecutor executor;
  auto spin_thread = std::make_unique<std::thread>([&]() {
    executor.add_node(mtc_node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(mtc_node->getNodeBaseInterface());
  });

  mtc_node->setupPlanningScene();
  mtc_node->doTask();
  spin_thread->join();
  rclcpp::shutdown();
  return 0;
}
```

`doTask()`:

```cpp
task_ = createTask();
task_.loadRobotModel(node_);          // внутри createTask()
try { task_.init(); }
catch (mtc::InitStageException& e) { RCLCPP_ERROR_STREAM(LOGGER, e); return; }

if (!task_.plan(5)) { RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed"); return; }
task_.introspection().publishSolution(*task_.solutions().front());   // для RViz
auto result = task_.execute(*task_.solutions().front());
if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) { /* ... */ }
```

Executor **обязателен** в отдельном потоке: без spin не обрабатываются ни
`/joint_states`, ни ответы сервисов планирования, и `plan()`/`execute()`
виснут.

## 3. Свойства задачи и фреймы

```cpp
task.stages()->setName("demo task");
task.loadRobotModel(node_);
task.setProperty("group", "left_arm");
task.setProperty("eef", "left_gripper");
task.setProperty("ik_frame", "openarm_left_ee_base_link");
```

Состояний `open` / `close` в SRDF v2 **нет** (см. модель), поэтому гриппером
через MTC-стадии `MoveTo` не управляют — только `FollowJointTrajectory`
(раздел 6).

## 4. Порядок стадий

Минимальный pick-конвейер (без управления пальцами):

| № | Стадия | Тип C++ | Назначение |
| :---: | :--- | :--- | :--- |
| 1 | `current` | `mtc::stages::CurrentState` | снимок состояния робота и planning scene |
| 2 | `move to pick` | `mtc::stages::Connect` | переход к pre-grasp (генератор + коннектор) |
| 3 | `approach` | `mtc::stages::MoveRelative` | прямолинейное движение к стакану |
| 4 | `grasp pose` | `mtc::stages::GeneratePose` или `GenerateGraspPose` | целевая поза кисти |
| 5 | `grasp pose IK` | `mtc::stages::ComputeIK` | отсев поз, где нет IK |
| 6 | `allow collision` | `mtc::stages::ModifyPlanningScene` | `allowCollisions(..., true)` для линков кисти и стакана |
| 7 | `attach object` | `mtc::stages::ModifyPlanningScene` | `attachObject("cup", ee_link)` |
| 8 | `lift object` | `mtc::stages::MoveRelative` | подъём по +Z |

`Connect` нужен между любыми двумя generator-стадиями: `CurrentState` и
`GeneratePose` — генераторы, они напрямую не стыкуются, поэтому между ними
ставится `Connect` с `PipelinePlanner`.

Весь pick заворачивают в `mtc::SerialContainer`:

```cpp
auto grasp = std::make_unique<mtc::SerialContainer>("pick");
task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });
```

## 5. Солверы

```cpp
auto sampling_planner    = std::make_shared<mtc::solvers::PipelinePlanner>(node_);  // OMPL
auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
auto cartesian_planner   = std::make_shared<mtc::solvers::CartesianPath>();
cartesian_planner->setMaxVelocityScalingFactor(0.3);
cartesian_planner->setMaxAccelerationScalingFactor(0.3);
cartesian_planner->setStepSize(0.005);
```

`MoveRelative` с `cartesian_planner` + `setDirection(Vector3Stamped)`:

```cpp
geometry_msgs::msg::Vector3Stamped vec;
vec.header.frame_id = "world";
vec.vector.z = 1.0;
stage->setDirection(vec);
```

## 6. Гриппер без MTC-стадий

В SRDF v2 у `left_gripper` нет именованных состояний, поэтому пальцы
управляются напрямую через action контроллера:

```cpp
using control_msgs::action::FollowJointTrajectory;
auto client = rclcpp_action::create_client<FollowJointTrajectory>(
    node_, "/left_gripper_controller/follow_joint_trajectory");
// joint name: openarm_left_finger_joint1, диапазон 0 .. 0.7854 рад
```

Имена action'ов (из `openarm_bimanual_moveit_config/config/openarm_v2.0/moveit_controllers.yaml`):

| Контроллер | Action |
| :--- | :--- |
| `left_joint_trajectory_controller` | `/left_joint_trajectory_controller/follow_joint_trajectory` |
| `right_joint_trajectory_controller` | `/right_joint_trajectory_controller/follow_joint_trajectory` |
| `left_gripper_controller` | `/left_gripper_controller/follow_joint_trajectory` |
| `right_gripper_controller` | `/right_gripper_controller/follow_joint_trajectory` |

Порядок: открыть пальцы **до** `execute()` (иначе кисть не подойдёт к
стакану), закрыть **после** успешного `execute()`.

## 7. Planning scene: стол и стакан

MTC не берёт объекты из MuJoCo. Стол и стакан добавляются в scene
вручную (координаты — из [`app/kiosk/config/barista_scene.xml`](../../kiosk/config/barista_scene.xml),
разбор в [`app/kiosk/config/README.md`](../../kiosk/config/README.md)):

```cpp
moveit_msgs::msg::CollisionObject object;
object.id = "cup";
object.header.frame_id = "world";
object.primitives.resize(1);
object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
object.primitives[0].dimensions = { 0.10, 0.04 };   // {height, radius}
object.pose.position = {0.40, 0.40, 0.452};
object.pose.orientation.w = 1.0;

moveit::planning_interface::PlanningSceneInterface psi;
psi.applyCollisionObject(object);
```

`CurrentState` захватывает текущую scene — поэтому позы добавлять **до** `task.init()`.

## 8. attachObject и touch_links

При `attachObject` MoveIt должен игнорировать коллизии между стаканом и
пальцами. В v2 пальцы — линки `openarm_left_ee_link1` / `..._link2`,
а не `hand`/`left_finger` (это v1):

```cpp
stages::ModifyPlanningScene::allowCollisions(
    "cup",
    task.getRobotModel()->getJointModelGroup("left_gripper")
        ->getLinkModelNamesWithCollisionGeometry(),
    true);
```

Перед `attachObject` обязательно разрешить эти коллизии, иначе планировщик
сочтёт стакан на пути пальцев столкновением.

## 9. RViz

1. Fixed Frame → `world` (не `panda_link0`).
2. Панель **Motion Planning Tasks** (плагин `moveit_task_constructor_visualization`).
3. В настройках панели **Task Solution Topic** → `/solution`.
4. После планирования выбрать решение → кнопка **Exec** — выполнить из RViz.

`task_.introspection().publishSolution(...)` выше нужен именно для отображения
в этой панели. В терминале MTC печатает дерево стадий со стрелками
`← / →`; нули в строке стадии — она не получила/не сгенерировала решение.

## 10. Частые ошибки

| Симптом | Причина |
| :--- | :--- |
| `Task planning failed`, все стадии `0 / 0 / 0` | первый stage — `CurrentState` в коллизии, или позиция недостижима |
| `InitStageException` | неверный `group`/`eef`/`ik_frame` или имя свойства |
| в RViz ничего нет | не выбран topic `/solution` или не вызывали `publishSolution` |
| гриппер «не закрывается» | в SRDF v2 нет `close`; нужен `FollowJointTrajectory` |
| `no /joint_states` | не запущен `start-mujoco.sh` / не поднят `joint_state_broadcaster` |

## 11. Окружение

ROS 2 Humble ставится и запускается **внутри distrobox `ros2-humble`**;
на хосте `/opt/ros/humble` нет. Сборка — из корня проекта
(`colcon build --packages-select <pkg>`). Подробнее — раздел
«Окружение и сборка» в [`AGENTS.md`](../../../AGENTS.md).
