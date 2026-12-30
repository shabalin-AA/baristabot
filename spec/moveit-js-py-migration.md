# Инструкция: миграция MoveIt-робота с JS на Python

## Архитектура после миграции

```
┌─────────────────────────────────────────────────────────┐
│  Node.js (app/kiosk)                                    │
│  • server.mjs — HTTP + SSE                              │
│  • orchestrator.mjs — бизнес-логика заказов             │
│  • Отправляет команды через ROS 2 сервисы:              │
│    /barista/execute_order                               │
│  • Получает статусы через ROS 2 топики:                 │
│    /barista/order_status                                │
└──────────────────────┬──────────────────────────────────┘
                       │ ROS 2
┌──────────────────────▼──────────────────────────────────┐
│  Python (app/robot)                                     │
│  • robot_node.py — ROS 2 нода                           │
│  • moveit_client.py — обёртка над pymoveit2             │
│  • cv_node.py — компьютерное зрение (потом)             │
│  • Подписывается на /barista/execute_order              │
│  • Публикует /barista/order_status                      │
└─────────────────────────────────────────────────────────┘
```

---

## Шаг 1: Создать структуру Python-модуля

```bash
mkdir -p app/robot
cd app/robot
```

**Файлы:**
```
app/robot/
├── package.xml              # ROS 2 пакет
├── setup.py                 # Установка
├── setup.cfg
├── resource/
│   └── robot                # Маркер для colcon
├── robot/
│   ├── __init__.py
│   ├── robot_node.py        # Главная нода
│   ├── moveit_client.py     # Обёртка над pymoveit2
│   └── cv_node.py           # CV (потом)
└── test/
    ├── test_moveit_client.py
    └── test_robot_node.py
```

---

## Шаг 2: Создать ROS 2 пакет

**`package.xml`:**
```xml
<?xml version="1.0"?>
<package format="3">
  <name>robot</name>
  <version>0.1.0</version>
  <description>Baristabot robot control node</description>
  <maintainer email="shabalin.aa@greendatasoft.ru">shabalin-aa</maintainer>
  <license>MIT</license>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>std_msgs</exec_depend>
  <exec_depend>moveit_msgs</exec_depend>
  <exec_depend>pymoveit2</exec_depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

**`setup.py`:**
```python
from setuptools import setup

package_name = 'robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shabalin-aa',
    maintainer_email='shabalin.aa@greendatasoft.ru',
    description='Baristabot robot control node',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_node = robot.robot_node:main',
            'cv_node = robot.cv_node:main',
        ],
    },
)
```

**`resource/robot`:**
```
(пустой файл)
```

---

## Шаг 3: Написать MoveIt-клиент на Python

**`robot/moveit_client.py`:**
```python
"""Обёртка над pymoveit2 для управления роботом OpenArm."""

import threading
from typing import Optional

import pymoveit2
from rclpy.node import Node
from geometry_msgs.msg import Pose


class MoveItClient:
    """Высокоуровневый клиент MoveIt."""

    def __init__(self, node: Node, group_name: str = "left_arm"):
        self.node = node
        self.group_name = group_name
        
        # Инициализация pymoveit2
        self.moveit2 = pymoveit2.MoveIt2(
            node=node,
            joint_names=[
                "openarm_left_joint1",
                "openarm_left_joint2",
                "openarm_left_joint3",
                "openarm_left_joint4",
                "openarm_left_joint5",
                "openarm_left_joint6",
                "openarm_left_joint7",
            ],
            base_link="openarm_left_base_link",
            end_effector_link="openarm_left_ee_base_link",
            group_name=group_name,
        )

    def move_to_pose(
        self,
        x: float,
        y: float,
        z: float,
        qx: float = 0.0,
        qy: float = 0.0,
        qz: float = 0.0,
        qw: float = 1.0,
        timeout: float = 10.0,
    ) -> bool:
        """Переместить кисть в позицию. Возвращает True при успехе."""
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw

        self.moveit2.move_to_pose(pose=pose)
        return self.moveit2.wait_until_executed(timeout=timeout)

    def move_to_joint_positions(self, positions: list[float], timeout: float = 10.0) -> bool:
        """Переместить суставы в заданные позиции."""
        self.moveit2.move_to_configuration(joint_positions=positions)
        return self.moveit2.wait_until_executed(timeout=timeout)

    def close_gripper(self) -> bool:
        """Закрыть gripper (пока мок)."""
        self.node.get_logger().info("closeGripper (мок)")
        return True

    def open_gripper(self) -> bool:
        """Открыть gripper (пока мок)."""
        self.node.get_logger().info("openGripper (мок)")
        return True

    def press_button(self) -> bool:
        """Нажать кнопку кофемашины (пока мок)."""
        self.node.get_logger().info("pressButton (мок)")
        return True

    def wait_for_duration(self, seconds: float) -> None:
        """Ждать указанное время."""
        import time
        time.sleep(seconds)
```

---

## Шаг 4: Написать ROS 2 ноду

**`robot/robot_node.py`:**
```python
"""ROS 2 нода для управления роботом. Получает команды от Node.js киоска."""

import json
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped

from .moveit_client import MoveItClient


class RobotNode(Node):
    """Нода управления роботом."""

    def __init__(self):
        super().__init__("barista_robot")
        
        # MoveIt клиент
        self.moveit_client = MoveItClient(self, group_name="left_arm")
        
        # Подписка на команды от Node.js
        self.command_sub = self.create_subscription(
            String,
            "/barista/execute_order",
            self.execute_order_callback,
            10,
        )
        
        # Публикация статусов обратно в Node.js
        self.status_pub = self.create_publisher(
            String,
            "/barista/order_status",
            10,
        )
        
        self.get_logger().info("Robot node initialized")

    def execute_order_callback(self, msg: String):
        """Обработать команду от оркестратора."""
        try:
            command = json.loads(msg.data)
            self.get_logger().info(f"Получена команда: {command}")
            
            action = command.get("action")
            params = command.get("params", {})
            
            if action == "move_to":
                success = self.moveit_client.move_to_pose(
                    x=params["x"],
                    y=params["y"],
                    z=params["z"],
                    qx=params.get("qx", 0.0),
                    qy=params.get("qy", 0.0),
                    qz=params.get("qz", 0.0),
                    qw=params.get("qw", 1.0),
                )
                self.publish_status("move_completed" if success else "move_failed")
            
            elif action == "close_gripper":
                self.moveit_client.close_gripper()
                self.publish_status("gripper_closed")
            
            elif action == "open_gripper":
                self.moveit_client.open_gripper()
                self.publish_status("gripper_opened")
            
            elif action == "press_button":
                self.moveit_client.press_button()
                self.publish_status("button_pressed")
            
            elif action == "wait":
                self.moveit_client.wait_for_duration(params.get("seconds", 1.0))
                self.publish_status("wait_completed")
            
            else:
                self.get_logger().error(f"Неизвестная команда: {action}")
                self.publish_status("unknown_command")
        
        except Exception as e:
            self.get_logger().error(f"Ошибка выполнения команды: {e}")
            self.publish_status("error", {"message": str(e)})

    def publish_status(self, status: str, extra: Optional[dict] = None):
        """Опубликовать статус выполнения."""
        data = {"status": status}
        if extra:
            data.update(extra)
        msg = String(data=json.dumps(data))
        self.status_pub.publish(msg)
        self.get_logger().info(f"Статус: {status}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
```

---

## Шаг 5: Изменить Node.js оркестратор

**`app/kiosk/orchestrator.mjs`** — заменить вызовы `robot.moveTo()` на публикацию ROS-топиков:

```javascript
// Было:
await robot.moveTo(position);

// Стало:
await sendRobotCommand('move_to', position);

// Новая функция:
function sendRobotCommand(action, params) {
  return new Promise((resolve, reject) => {
    const command = { action, params };
    const msg = new StringMessage();
    msg.data = JSON.stringify(command);
    
    // Подписка на ответ
    const statusSub = node.createSubscription(
      'std_msgs/msg/String',
      '/barista/order_status',
      (msg) => {
        const status = JSON.parse(msg.data);
        if (status.status.includes('completed')) {
          statusSub.destroy();
          resolve();
        } else if (status.status.includes('failed') || status.status === 'error') {
          statusSub.destroy();
          reject(new Error(status.message || 'Robot command failed'));
        }
      }
    );
    
    // Отправить команду
    commandPub.publish(msg);
    
    // Таймаут
    setTimeout(() => {
      statusSub.destroy();
      reject(new Error('Robot command timeout'));
    }, 30000);
  });
}
```

---

## Шаг 6: Собрать и запустить

```bash
# Собрать Python-пакет
cd app/robot
colcon build --packages-select robot

# Запустить в одном терминале
source install/setup.bash
ros2 run robot robot_node

# Запустить киоск в другом терминале
cd app/kiosk
node server.mjs
```

---

## Шаг 7: Тестирование

**`test/test_moveit_client.py`:**
```python
import pytest
from unittest.mock import Mock
from robot.moveit_client import MoveItClient


def test_move_to_pose():
    node = Mock()
    client = MoveItClient(node)
    
    # Мок pymoveit2
    client.moveit2.move_to_pose = Mock()
    client.moveit2.wait_until_executed = Mock(return_value=True)
    
    result = client.move_to_pose(0.36, 0.05, -0.25)
    
    assert result is True
    client.moveit2.move_to_pose.assert_called_once()


def test_close_gripper():
    node = Mock()
    client = MoveItClient(node)
    
    result = client.close_gripper()
    assert result is True
```

---

## Что делать со старым JS-кодом

**Вариант A: Удалить сразу**
```bash
rm app/kiosk/ops/moveit_robot.mjs
rm app/kiosk/test/moveit_robot.test.mjs
```

**Вариант B: Оставить для отката**
```bash
mv app/kiosk/ops/moveit_robot.mjs app/kiosk/ops/moveit_robot.mjs.bak
```

Рекомендую **Вариант A** — код в Git, всегда можно восстановить.

---

## Пошаговый план миграции

1. **Создать Python-пакет** (Шаг 1-2) — 30 мин
2. **Написать MoveIt-клиент** (Шаг 3) — 1 час
3. **Написать ROS 2 ноду** (Шаг 4) — 1 час
4. **Изменить оркестратор** (Шаг 5) — 2 часа
5. **Написать тесты** (Шаг 7) — 1 час
6. **Интеграционное тестирование** — 2 часа
7. **Удалить старый JS-код** — 10 мин

**Итого:** ~8 часов работы.

---

## Критерии готовности

- [ ] Python-нода запускается: `ros2 run robot robot_node`
- [ ] Node.js отправляет команду → Python выполняет → статус возвращается
- [ ] MoveIt двигает руку к заданной позиции
- [ ] Обработка ошибок (таймаут, недостижимая точка)
- [ ] Тесты Python-модуля проходят
- [ ] Старый JS-код удалён

---

## Риски и митигация

| Риск | Митигация |
|------|-----------|
| pymoveit2 не работает с OpenArm | Использовать rclpy напрямую, формировать goal вручную (как в JS) |
| Задержка между Node.js и Python | ROS 2 топики быстрые (<10ms), приемлемо |
| Сложность отладки двух процессов | Логирование в обе стороны, `ros2 topic echo` |

---

Готово. Инструкция покрывает полный цикл миграции. Начинай с Шага 1!
