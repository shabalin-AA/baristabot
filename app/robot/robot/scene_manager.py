"""Менеджер 3D-сцены MoveIt: Planning Scene и преобразование координат.

Ответственность модуля:
  * перевод координат объектов из произвольного TF-фрейма (world, камера) в
    систему `base_link` выбранной руки через `tf2_ros`;
  * добавление, обновление и удаление примитивов коллизий
    (`BOX` для стола и препятствий, `CYLINDER` для стаканов и темпера);
  * жизненный цикл прикрепления объекта к кисти
    (`attach` / `detach`) с явным списком `touch_links`.

Все имена линков и фреймы берутся из `config/grasp_params.yaml`.
"""

from __future__ import annotations

import time
from typing import Iterable, Optional, Sequence, Tuple

from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException

from .config_loader import GraspParams, SceneObjectConfig
from .moveit_interface import MoveItInterface

# Задержка на применение изменений planning scene, если у pymoveit2 нет
# синхронного update_planning_scene().
SCENE_SYNC_FALLBACK_SEC = 0.3
TF_TIMEOUT_SEC = 2.0

Vec3 = Tuple[float, float, float]


class SceneManager:
    """Синхронизация объектов сцены в `PlanningScene` MoveIt."""

    def __init__(
        self,
        moveit: MoveItInterface,
        tf_buffer: Buffer,
        params: GraspParams,
        node,
        tf_timeout_sec: float = TF_TIMEOUT_SEC,
    ):
        """Создать менеджер сцены.

        Args:
            moveit: интерфейс MoveIt (доступ к collision objects).
            tf_buffer: буфер TF для преобразования фреймов.
            params: конфигурация пайплайна.
            node: ROS 2 нода (нужна для тайстемпов и TF-listener).
            tf_timeout_sec: таймаут ожидания трансфярма в одном преобразовании.
        """
        self._moveit = moveit
        self._tf_buffer = tf_buffer
        self._params = params
        self._node = node
        self._tf_timeout_sec = tf_timeout_sec

    # ------------------------------------------------------------------
    # Преобразование координат
    # ------------------------------------------------------------------

    @property
    def base_link(self) -> str:
        """Имя базового линка руки (целевой фрейм сцены)."""
        return self._params.robot.base_link

    def to_base(
        self, position: Sequence[float], from_frame: Optional[str] = None
    ) -> Vec3:
        """Перевести точку из `from_frame` (по умолчанию world) в `base_link`."""
        return self._transform(position, from_frame, self.base_link)

    def to_world(
        self, position: Sequence[float], frame: Optional[str] = None
    ) -> Vec3:
        """Перевести точку из `frame` (по умолчанию `base_link`) в `world`."""
        return self._transform(position, frame or self.base_link, self._params.robot.world_frame)

    def _transform(
        self, position: Sequence[float], source: Optional[str], target: str
    ) -> Vec3:
        """Общее преобразование точки через TF-буфер."""
        origin = source or self._params.robot.world_frame
        if origin == target:
            return tuple(float(value) for value in position)

        # Регистрирует преобразования для geometry_msgs (PointStamped и др.):
        # без этого Buffer.transform() падает с TypeException.
        import tf2_geometry_msgs  # noqa: F401

        point = PointStamped()
        point.header.frame_id = origin
        point.header.stamp = self._node.get_clock().now().to_msg()
        point.point.x, point.point.y, point.point.z = (
            float(position[0]),
            float(position[1]),
            float(position[2]),
        )
        try:
            transformed = self._tf_buffer.transform(
                point, target, timeout=Duration(seconds=self._tf_timeout_sec)
            )
        except TransformException as err:
            raise RuntimeError(
                f"TF: не удалось перевести {origin} -> {target}: {err}"
            ) from err
        return (
            float(transformed.point.x),
            float(transformed.point.y),
            float(transformed.point.z),
        )

    def wait_for_tf(self, timeout_sec: float = 10.0) -> bool:
        """Дождаться появления трансфярма world -> base_link."""
        deadline = time.monotonic() + max(0.0, timeout_sec)
        target = self.base_link
        source = self._params.robot.world_frame
        while time.monotonic() < deadline:
            try:
                self._tf_buffer.lookup_transform(target, source, Time())
                return True
            except TransformException:
                time.sleep(0.2)
        return False

    # ------------------------------------------------------------------
    # Примитивы коллизий
    # ------------------------------------------------------------------

    def add_box(
        self,
        obj_id: str,
        position: Sequence[float],
        size: Sequence[float],
        frame: Optional[str] = None,
        quat_xyzw: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    ) -> Vec3:
        """Добавить или заменить box-препятствие (стол, стенд, кофемашина).

        `position` задаётся в `frame` (по умолчанию world) и переводится в
        `base_link`. Возвращает координату в `base_link`.
        """
        base_position = self.to_base(position, frame)
        self._moveit.add_collision_box(
            obj_id=obj_id,
            position=base_position,
            size=size,
            quat_xyzw=quat_xyzw,
            frame_id=self.base_link,
        )
        return base_position

    def add_cylinder(
        self,
        obj_id: str,
        position: Sequence[float],
        height: float,
        radius: float,
        frame: Optional[str] = None,
        quat_xyzw: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
    ) -> Vec3:
        """Добавить или заменить цилиндр (стакан, темпер, питчер).

        `position` задаётся в `frame` (по умолчанию world). Возвращает
        координату в `base_link`.
        """
        base_position = self.to_base(position, frame)
        self._moveit.add_collision_cylinder(
            obj_id=obj_id,
            position=base_position,
            height=float(height),
            radius=float(radius),
            quat_xyzw=quat_xyzw,
            frame_id=self.base_link,
        )
        return base_position

    def add_from_config(self, name: str) -> Vec3:
        """Добавить объект сцены из секции `scene` конфига.

        Возвращает координату объекта в `base_link`. Обновление существующего
        объекта с тем же `id` выполняется повторным `add_collision_*` с тем же
        id — MoveIt заменяет примитив целиком.
        """
        config = self._scene_object(name)
        if config.type == "cylinder":
            height, radius = config.size
            position = self.add_cylinder(
                config.id, config.position, height, radius, config.frame
            )
        elif config.type == "box":
            position = self.add_box(config.id, config.position, config.size, config.frame)
        else:
            raise ValueError(
                f"Неизвестный тип объекта '{config.type}' для '{name}' "
                "(ожидается box или cylinder)"
            )
        self.sync()
        return position

    def remove(self, obj_id: str) -> None:
        """Удалить объект из planning scene."""
        self._moveit.remove_collision_object(obj_id)
        self.sync()

    def clear(self, obj_ids: Optional[Iterable[str]] = None) -> None:
        """Удалить объекты сцены (по умолчанию все из конфига)."""
        names = list(obj_ids) if obj_ids else list(self._params.scene)
        for name in names:
            self.remove(self._scene_object(name).id)

    def move(
        self, obj_id: str, position: Sequence[float], frame: Optional[str] = None
    ) -> None:
        """Передвинуть объект (для обратной связи от CV-ноды)."""
        self._moveit.move_collision(
            obj_id=obj_id,
            position=self.to_base(position, frame),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
            frame_id=self.base_link,
        )
        self.sync()

    # ------------------------------------------------------------------
    # Прикрепление объекта к кисти
    # ------------------------------------------------------------------

    def attach(
        self,
        obj_id: str,
        link_name: Optional[str] = None,
        touch_links: Optional[Sequence[str]] = None,
    ) -> None:
        """Прикрепить объект к кисти, разрешив контакт только с `touch_links`.

        Без явного списка `touch_links` MoveIt трактует attached-объект как
        коллидирующий со всей моделью робота, и планирование при переносе
        начинает падать на самоколлизиях.
        """
        self._moveit.attach_collision_object(
            obj_id=obj_id,
            link_name=link_name or self._params.robot.ee_link,
            touch_links=touch_links or self._params.robot.touch_links,
        )
        self.sync()

    def detach(self, obj_id: str) -> None:
        """Открепить объект от кисти (при постановке на стол)."""
        self._moveit.detach_collision_object(obj_id)
        self.sync()

    # ------------------------------------------------------------------
    # Служебное
    # ------------------------------------------------------------------

    def sync(self, timeout_sec: float = 1.0) -> bool:
        """Дождаться применения изменений planning scene.

        Публикаторы `collision_object` в pymoveit2 асинхронны: без ожидания
        следующий план может уйти в move_group до применения правки.
        """
        return self._moveit.update_planning_scene(timeout_sec=timeout_sec)

    def _scene_object(self, name: str) -> SceneObjectConfig:
        try:
            return self._params.scene[name]
        except KeyError as err:
            raise KeyError(
                f"В секции scene конфига нет объекта '{name}'; "
                f"доступны: {sorted(self._params.scene)}"
            ) from err