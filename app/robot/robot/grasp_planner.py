"""Генератор кандидатных поз захвата и IK-фильтр.

Геометрический и кинематический решатель: принимает координаты и габариты
объекта в системе `base_link`, строит веер кандидатных подходов, проверяет
достижимость **всех** точек цепочки обратной кинематикой ещё до начала
движения и ранжирует выживших по стоимости.

Режимы:
  * `SIDE_GRASP` — боковой захват стаканов и питчеров: вектор подхода лежит
    в горизонтальной плоскости XY на высоте `object.z + z_bias`;
  * `TOP_GRASP` — захват сверху для темпера и крышек: подход вдоль -Z,
    ориентация вращается вокруг оси Z.

MoveIt Task Constructor не используется: только `pymoveit2` +
`scipy.spatial.transform.Rotation` + `tf2_ros`.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from .config_loader import GraspParams
from .moveit_interface import MoveItInterface

try:  # scipy входит в стандартное окружение ROS Humble, но не всегда в venv
    from scipy.spatial.transform import Rotation
except ImportError:  # pragma: no cover - фолбэк для окружений без scipy
    Rotation = None

SIDE_GRASP = "side"
TOP_GRASP = "top"
GRASP_MODES = (SIDE_GRASP, TOP_GRASP)

# Имена точек траектории; порядок соответствует последовательности наезда.
PRE_GRASP = "pre_grasp"
GRASP = "grasp"
LIFT = "lift"
# Постановка: `place_pre` — над целевой точкой, `place` — сама целевая точка
# с ориентацией захвата. exist_before_ik помечает точки, которые имеют смысл
# только вместе с точкой захвата (см. `_check_candidate`).
PLACE_PRE = "place_pre"
PLACE = "place"
# Точки, которые проверяются IK только когда задана цель постановки: их
# геометрия привязана к grasp_pos, поэтому без него они бессмысленны.
PLACE_POINTS = (PLACE_PRE, PLACE)

# Код успеха в moveit_msgs/msg/MoveItErrorCodes. Именно 1, а не 0 — сравнение
# с нулём отбрасывает успешные решения. Ошибки этого сервиса: NO_IK_SOLUTION =
# -31, INVALID_GROUP_NAME = -15, INVALID_LINK_NAME = -18, FRAME_TRANSFORM_FAILURE
# = -21.
IK_SUCCESS_CODE = 1

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]


# ----------------------------------------------------------------------
# Кватернионы (xyzw)
# ----------------------------------------------------------------------


def _quat_mul(left: Quat, right: Quat) -> Quat:
    """Hamilton-произведение кватернионов xyzw."""
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _quat_normalize(quat: Quat) -> Quat:
    """Нормировать кватернион (защита от нулевой нормы)."""
    norm = math.sqrt(sum(value * value for value in quat))
    if norm <= 0.0:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(value / norm for value in quat)


def _z_rotation(yaw: float) -> Quat:
    """Кватернион поворота вокруг оси Z на `yaw` (радианы)."""
    if Rotation is not None:
        return tuple(float(value) for value in Rotation.from_euler("z", yaw).as_quat())
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _quat_matrix(quat: Quat) -> List[List[float]]:
    """Матрица поворота 3x3 по кватерниону xyzw."""
    x, y, z, w = _quat_normalize(quat)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def approach_of(mode: str, yaw: float) -> Vec3:
    """Единичный вектор подхода в `base_link` для режима и угла веера."""
    if mode == TOP_GRASP:
        # Подход сверху вниз; предпостановочная точка уходит против него.
        return (0.0, 0.0, -1.0)
    return (math.cos(yaw), math.sin(yaw), 0.0)


def place_positions(
    grasp_pos: Vec3,
    center: Vec3,
    approach: Vec3,
    place_target: Vec3,
    pre_grasp_dist: float,
) -> Tuple[Vec3, Vec3]:
    """Точки `(place, place_pre)` кисти для центра объекта в `place_target`.

    MoveIt при attach запоминает относительный трансформ объекта относительно
    ee, и это смещение равно `grasp_pos - center`. Чтобы после постановки
    центр объекта оказался в `place_target`, кисть должна идти в
    `place_target + (grasp_pos - center)`; `place_pre` отстоит от этой точки
    против вектора подхода.
    """
    offset = tuple(target - source for target, source in zip(grasp_pos, center))
    place_pos: Vec3 = tuple(
        value + shift for value, shift in zip(place_target, offset)
    )
    place_pre_pos: Vec3 = tuple(
        value - direction * pre_grasp_dist
        for value, direction in zip(place_pos, approach)
    )
    return place_pos, place_pre_pos


def fan_deltas(max_delta_deg: float, step_deg: float) -> List[float]:
    """Последовательность отклонений `[0, +s, -s, +2s, -2s, ...]` в градусах.

    Нулевое отклонение идёт первым, чтобы при равной стоимости выигрывал
    подход строго вдоль направления на объект.
    """
    if step_deg <= 0.0:
        raise ValueError("step_deg должен быть положительным")
    steps = int(max_delta_deg // step_deg)
    deltas = [0.0]
    for index in range(1, steps + 1):
        deltas.append(index * step_deg)
        deltas.append(-index * step_deg)
    return deltas


# ----------------------------------------------------------------------
# Модели данных
# ----------------------------------------------------------------------


@dataclass(frozen=True)
class ObjectSpec:
    """Описание захватываемого объекта в системе `base_link`.

    `center` — центр объекта; для `SIDE_GRASP` используется его боковая
    поверхность, для `TOP_GRASP` — верхняя площадка. `closed_gripper` —
    значение сустава пальцев, соответствующее этому предмету.
    """

    id: str
    mode: str = SIDE_GRASP
    center: Vec3 = (0.0, 0.0, 0.0)
    height: float = 0.0
    radius: float = 0.0
    size: Vec3 = (0.0, 0.0, 0.0)
    closed_gripper: Optional[float] = None
    # Куда ставить объект после захвата (в `base_link`). Если задано, в
    # цепочку добавляются точки `place_pre` и `place`, и их достижимость
    # проверяется вместе с остальными.
    place_target: Optional[Vec3] = None

    def __post_init__(self) -> None:
        if self.mode not in GRASP_MODES:
            raise ValueError(f"Неизвестный режим захвата '{self.mode}'; {GRASP_MODES}")


@dataclass(frozen=True)
class Waypoint:
    """Одна точка траектории с ориентацией кисти."""

    name: str
    position: Vec3
    quat_xyzw: Quat


@dataclass
class GraspCandidate:
    """Кандидатная поза захвата с результатом проверки IK по всем точкам."""

    mode: str
    yaw: float
    delta_deg: float
    direct_yaw: float
    waypoints: Tuple[Waypoint, ...]
    # Центр объекта и единичный вектор подхода в `base_link`: нужны, чтобы
    # пересчитать точки постановки под новую цель без повторного построения
    # всего веера кандидатов.
    center: Vec3 = (0.0, 0.0, 0.0)
    approach: Vec3 = (1.0, 0.0, 0.0)
    ik: Dict[str, Optional[List[float]]] = field(default_factory=dict)
    cost: float = math.inf

    @property
    def valid(self) -> bool:
        """Кандидат годен, если решается IK во всех точках цепочки."""
        return all(solution is not None for solution in self.ik.values())

    @property
    def failed_points(self) -> List[str]:
        """Имена точек, для которых IK не нашёл решения."""
        return [name for name, solution in self.ik.items() if solution is None]

    def waypoint(self, name: str) -> Waypoint:
        """Точка траектории по имени (KeyError, если её нет)."""
        for item in self.waypoints:
            if item.name == name:
                return item
        raise KeyError(f"В кандидате нет точки '{name}'")

    def solution(self, name: str) -> Optional[List[float]]:
        """Решение IK для точки `name` (или None)."""
        return self.ik.get(name)

    def summary(self) -> str:
        """Однострочное описание кандидата для логов."""
        points = " ".join(
            f"{name}={'OK' if solution else 'FAIL'}"
            for name, solution in self.ik.items()
        )
        return (
            f"{self.mode} yaw={math.degrees(self.yaw):+7.1f}° "
            f"(delta={self.delta_deg:+6.1f}°) cost={self.cost:6.2f} {points}"
        )


# ----------------------------------------------------------------------
# Генератор
# ----------------------------------------------------------------------


class GraspPlanner:
    """Строит и фильтрует кандидатные позы захвата для объекта."""

    def __init__(
        self, moveit: MoveItInterface, params: GraspParams, node=None
    ):
        """Создать планировщик поз захвата.

        Args:
            moveit: интерфейс MoveIt (нужен для фолбэка `compute_ik`).
            params: конфигурация пайплайна.
            node: ROS 2 нода — обязательна для сервиса `compute_ik` и маркеров.
        """
        self._moveit = moveit
        self._params = params
        self._node = node
        self._ik_client = None
        self._fk_client = None
        self._marker_pub = None
        # Последний код ошибки от сервиса IK: MoveIt не возвращает его в
        # None-решении, а без него диагностику не разобрать.
        self.last_ik_error: Optional[Tuple[int, str]] = None
        # Последнее сообщение /joint_states. Нужно как robot_state в IK-запросе:
        # с пустым joint_state move_group отвечает "Found empty JointState
        # message" и NO_IK_SOLUTION, даже не пытаясь решать.
        self._joint_state_msg = None
        self._start_state_warned = False
        if node is not None:
            self._subscribe_joint_states(node)

    def _subscribe_joint_states(self, node) -> None:
        """Подписка на /joint_states — собственный источник стартовой позы.

        Дублируем подписку pymoveit2: доступ к его внутреннему состоянию не
        гарантирован между версиями, а без robot_state сервис compute_ik не
        работает.
        """
        from rclpy.qos import (
            QoSProfile,
            QoSHistoryPolicy,
            QoSReliabilityPolicy,
        )
        from sensor_msgs.msg import JointState

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        node.create_subscription(JointState, "joint_states", self._on_joint_state, qos)

    def _on_joint_state(self, message) -> None:
        """Сохранить последнее сообщение /joint_states."""
        self._joint_state_msg = message

    # ------------------------------------------------------------------
    # Публичный API
    # ------------------------------------------------------------------

    def generate(
        self,
        obj: ObjectSpec,
        place_target: Optional[Vec3] = None,
        check_ik: bool = True,
    ) -> List[GraspCandidate]:
        """Построить веер кандидатов и отфильтровать их по IK.

        `place_target` — точка постановки в `base_link`; если задана, в
        цепочку добавляются точки `place_pre` и `place`, и их достижимость
        проверяется вместе с остальными.
        """
        candidates = self._build_candidates(obj, place_target)
        if check_ik:
            for candidate in candidates:
                self._check_candidate(candidate)
        self._rank(candidates)
        if self._params.debug.markers_enabled and self._node is not None:
            self.publish(candidates)
        return candidates

    def best(
        self, candidates: Sequence[GraspCandidate]
    ) -> Optional[GraspCandidate]:
        """Лучший валидный кандидат (минимум стоимости) или None."""
        valid = [candidate for candidate in candidates if candidate.valid]
        if not valid:
            return None
        return min(valid, key=lambda candidate: candidate.cost)

    def retarget_place(
        self, candidate: GraspCandidate, place_target: Vec3
    ) -> Optional[GraspCandidate]:
        """Пересчитать точки постановки кандидата под новую цель.

        Геометрия подхода не меняется, поэтому IK проверяется только для пары
        `place_pre`/`place` — от решения точки захвата, чтобы последовательность
        суставов осталась непрерывной. None значит «в эту точку не дотянуться».
        """
        grasp_pos = candidate.waypoint(GRASP).position
        place_pos, place_pre_pos = place_positions(
            grasp_pos=grasp_pos,
            center=candidate.center,
            approach=candidate.approach,
            place_target=tuple(float(value) for value in place_target),
            pre_grasp_dist=self._params.grasp.pre_grasp_dist,
        )
        quat = candidate.waypoint(GRASP).quat_xyzw
        start = candidate.solution(GRASP)
        solutions: Dict[str, Optional[List[float]]] = {}
        for name, position in ((PLACE_PRE, place_pre_pos), (PLACE, place_pos)):
            solutions[name] = self.compute_ik(position, quat, start)
            if solutions[name] is not None:
                start = solutions[name]
        if any(solution is None for solution in solutions.values()):
            return None

        rest = tuple(
            waypoint
            for waypoint in candidate.waypoints
            if waypoint.name not in PLACE_POINTS
        )
        return GraspCandidate(
            mode=candidate.mode,
            yaw=candidate.yaw,
            delta_deg=candidate.delta_deg,
            direct_yaw=candidate.direct_yaw,
            waypoints=rest
            + (
                Waypoint(PLACE_PRE, place_pre_pos, quat),
                Waypoint(PLACE, place_pos, quat),
            ),
            center=candidate.center,
            approach=candidate.approach,
            ik={**candidate.ik, **solutions},
            cost=candidate.cost,
        )

    def publish(self, candidates: Sequence[GraspCandidate]) -> None:
        """Опубликовать MarkerArray с кандидатами для отладки в RViz.

        Зелёные стрелки — валидные позы, красные — отброшенные по IK.
        """
        if self._node is None:
            raise RuntimeError(
                "GraspPlanner создан без ноды: маркеры недоступны"
            )
        from visualization_msgs.msg import MarkerArray

        if self._marker_pub is None:
            self._marker_pub = self._node.create_publisher(
                MarkerArray, self._params.debug.markers_topic, 10
            )

        message = MarkerArray()
        stamp = self._node.get_clock().now().to_msg()
        for index, candidate in enumerate(candidates):
            message.markers.append(
                self._approach_marker(index, candidate, stamp, candidate.valid)
            )
        self._marker_pub.publish(message)

    def clear_markers(self) -> None:
        """Убрать все маркеры кандидатов из RViz."""
        if self._node is None or self._marker_pub is None:
            return
        from std_msgs.msg import Header
        from visualization_msgs.msg import Marker, MarkerArray

        header = Header()
        header.frame_id = self._params.robot.base_link
        header.stamp = self._node.get_clock().now().to_msg()
        self._marker_pub.publish(
            MarkerArray(
                markers=[
                    Marker(
                        header=header,
                        ns="grasp_candidates",
                        type=Marker.DELETEALL,
                    )
                ]
            )
        )

    # ------------------------------------------------------------------
    # Построение геометрии
    # ------------------------------------------------------------------

    def _build_candidates(
        self, obj: ObjectSpec, place_target: Optional[Vec3]
    ) -> List[GraspCandidate]:
        """Построить веер кандидатов без проверки IK."""
        grasp = self._params.grasp
        center = tuple(float(value) for value in obj.center)
        direct_yaw = math.atan2(center[1], center[0])

        if obj.mode == TOP_GRASP:
            base_quat = grasp.top.quat_xyzw
            tcp_offset = grasp.top.tcp_offset
            max_delta_deg = grasp.top.max_delta_deg
            step_deg = grasp.top.step_deg
        else:
            base_quat = grasp.side.quat_xyzw
            tcp_offset = grasp.tcp_offset
            max_delta_deg = grasp.side.max_delta_deg
            step_deg = grasp.side.step_deg

        candidates: List[GraspCandidate] = []
        for delta_deg in fan_deltas(max_delta_deg, step_deg):
            yaw = direct_yaw + math.radians(delta_deg)
            quat = _quat_normalize(_quat_mul(_z_rotation(yaw), base_quat))
            waypoints = self._waypoints(
                obj, center, yaw, quat, tcp_offset, place_target
            )
            candidates.append(
                GraspCandidate(
                    mode=obj.mode,
                    yaw=yaw,
                    delta_deg=delta_deg,
                    direct_yaw=direct_yaw,
                    waypoints=tuple(waypoints),
                    center=center,
                    approach=approach_of(obj.mode, yaw),
                )
            )
        return candidates

    def _waypoints(
        self,
        obj: ObjectSpec,
        center: Vec3,
        yaw: float,
        quat: Quat,
        tcp_offset: float,
        place_target: Optional[Vec3],
    ) -> List[Waypoint]:
        """Точки `pre_grasp -> grasp -> lift` (и `place_pre -> place`)."""
        grasp = self._params.grasp
        cx, cy, cz = center

        if obj.mode == TOP_GRASP:
            # Подход сверху: ee стоит над центром объекта, на расстоянии
            # tcp_offset по вертикали; z_bias к высоте не применяется.
            # Направление подхода сверху вниз: от точки постановки
            # предпостановочная точка уходит вверх по этому вектору.
            approach = (0.0, 0.0, -1.0)
            grasp_pos: Vec3 = (cx, cy, cz + tcp_offset)
            pre_pos: Vec3 = (cx, cy, grasp_pos[2] + grasp.pre_grasp_dist)
        else:
            # Боковой захват: вектор подхода в плоскости XY, ee отстоит от
            # центра объекта на tcp_offset в направлении, обратном подходу.
            approach_x = math.cos(yaw)
            approach_y = math.sin(yaw)
            approach = (approach_x, approach_y, 0.0)
            grasp_z = cz + grasp.z_bias
            grasp_pos = (
                cx - approach_x * tcp_offset,
                cy - approach_y * tcp_offset,
                grasp_z,
            )
            pre_pos = (
                cx - approach_x * (tcp_offset + grasp.pre_grasp_dist),
                cy - approach_y * (tcp_offset + grasp.pre_grasp_dist),
                grasp_z,
            )

        lift_pos: Vec3 = (grasp_pos[0], grasp_pos[1], grasp_pos[2] + grasp.lift_height)
        waypoints = [
            Waypoint(PRE_GRASP, pre_pos, quat),
            Waypoint(GRASP, grasp_pos, quat),
            Waypoint(LIFT, lift_pos, quat),
        ]

        if place_target is not None:
            place_pos, place_pre_pos = place_positions(
                grasp_pos=grasp_pos,
                center=center,
                approach=approach,
                place_target=place_target,
                pre_grasp_dist=grasp.pre_grasp_dist,
            )
            waypoints.append(Waypoint(PLACE_PRE, place_pre_pos, quat))
            waypoints.append(Waypoint(PLACE, place_pos, quat))

        return waypoints

    # ------------------------------------------------------------------
    # IK-фильтр и ранжирование
    # ------------------------------------------------------------------

    def _check_candidate(self, candidate: GraspCandidate) -> None:
        """Проверить IK во всех точках цепочки до начала движения.

        Каждая следующая точка решается от решения предыдущей, чтобы
        последовательность суставов была непрерывной и не «прыгала».
        """
        start = self._start_state()
        for waypoint in candidate.waypoints:
            solution = self.compute_ik(
                waypoint.position, waypoint.quat_xyzw, start
            )
            candidate.ik[waypoint.name] = solution
            if solution is not None:
                start = solution

    def describe(self, candidate: GraspCandidate) -> str:
        """Текстовое описание кандидата с координатами точек (для отладки)."""
        lines = [candidate.summary()]
        if self.last_ik_error is not None:
            lines.append(
                f"      последняя ошибка IK: код={self.last_ik_error[0]} "
                f"({self.last_ik_error[1]})"
            )
        start = self._current_positions()
        lines.append(
            "      старт IK: "
            + (
                ", ".join(f"{v:+.3f}" for v in start)
                if start
                else "нет /joint_states (home)"
            )
        )
        for waypoint in candidate.waypoints:
            pos = ", ".join(f"{value:+.3f}" for value in waypoint.position)
            quat = ", ".join(f"{value:+.3f}" for value in waypoint.quat_xyzw)
            status = "OK" if candidate.ik.get(waypoint.name) else "FAIL"
            lines.append(
                f"      {waypoint.name:10s} {status}  xyz=[{pos}]  quat=[{quat}]"
            )
        return "\n".join(lines)

    def self_test(self) -> bool:
        """Проверить, что IK-путь в принципе работает.

        Решаем IK для позы, которую сама же вернула прямая кинематика: такое
        решение заведомо существует. Если и оно не находится, проблема не в
        геометрии захвата, а в параметрах запроса (группа/линк) — и гнать
        кандидатов бессмысленно.

        При отказе перебираем комбинации `group_name` × `ik_link_name`, чтобы
        сразу увидеть, какая из них рабочая.
        """
        if self._node is None:
            self._log("самотест: планировщик без ноды")
            return False
        start = self._current_positions()
        if start is None:
            self._log("самотест: нет /joint_states, нечего проверять")
            return False

        pose = self._compute_fk(start)
        if pose is None:
            self._log("самотест: FK не вернул позу — проверь compute_fk")
            return False
        position, quat = pose
        matrix = _quat_matrix(quat)
        fingers = [-matrix[index][2] for index in range(3)]
        self._log(
            f"самотест FK: ee xyz=[{position[0]:+.3f}, {position[1]:+.3f}, "
            f"{position[2]:+.3f}]  пальцы(-Z)=["
            + ", ".join(f"{value:+.2f}" for value in fingers)
            + "]"
        )

        solution = self.compute_ik(position, quat, start)
        if solution is not None:
            self._log("самотест IK на свою же позу: OK")
            return True

        self._log(
            "самотест IK на свою же позу: FAIL — IK-путь не работает, "
            "дело не в геометрии захвата"
        )
        if self.last_ik_error is not None:
            self._log(
                f"  последний код: {self.last_ik_error[0]} "
                f"({self.last_ik_error[1]})"
            )

        arm = self._params.robot.arm
        ee = self._params.robot.ee_link
        prefix = f"openarm_{arm}_"
        variants = [
            (self._params.robot.group_name, ee),
            (self._params.robot.group_name, ""),
            ("", ee),
            (self._params.robot.group_name, f"{prefix}link6"),
            (self._params.robot.group_name, f"{prefix}link7"),
            ("", ""),
        ]
        self._log("перебор параметров запроса (цель = поза от compute_fk):")
        for group_name, ik_link in variants:
            code = self._probe_ik(position, quat, start, group_name, ik_link)
            label = "OK" if code == IK_SUCCESS_CODE else f"код={code}"
            self._log(
                f"  group={group_name or '<пусто>':10s} "
                f"ik_link={ik_link or '<по умолчанию>':32s} {label}"
            )
        return False

    def _log(self, message: str) -> None:
        """Вывести отладочное сообщение через логгер ноды."""
        if self._node is not None:
            self._node.get_logger().info(message)
        else:
            print(message)

    def _apply_solver_timeout(self, request) -> None:
        """Проставить `IKRequest.timeout` из `grasp.ik.solver_timeout_sec`.

        KDL в Humble не читает параметр `kinematics_solver_timeout`, а поле
        `timeout` запроса move_group передаёт в `setFromIK` напрямую: при 0
        солвер делает ровно одну попытку от сида, при >0 после неудачи
        пересевает позу случайными значениями и повторяет до истечения времени.
        """
        from builtin_interfaces.msg import Duration

        value = float(self._params.grasp.ik.solver_timeout_sec)
        whole = int(value)
        request.ik_request.timeout = Duration(
            sec=whole, nanosec=int(round((value - whole) * 1e9))
        )

    def _probe_ik(
        self,
        position: Vec3,
        quat_xyzw: Quat,
        start_positions: Sequence[float],
        group_name: str,
        ik_link_name: str,
    ) -> int:
        """Один запрос `compute_ik` с заданными параметрами; вернуть код ошибки.

        Значения вне диапазона MoveItErrorCode (<= -100) — собственные
        сентинелы: -100 нет ноды, -101 нет сервиса, -102 таймаут.
        """
        if self._node is None:
            return -100
        from moveit_msgs.srv import GetPositionIK

        if self._ik_client is None:
            self._ik_client = self._node.create_client(
                GetPositionIK, "compute_ik"
            )
        if not self._ik_client.wait_for_service(
            timeout_sec=self._params.grasp.ik.server_timeout_sec
        ):
            return -101

        request = GetPositionIK.Request()
        request.ik_request.group_name = group_name
        if ik_link_name:
            request.ik_request.ik_link_name = ik_link_name
        request.ik_request.avoid_collisions = False
        self._apply_solver_timeout(request)
        request.ik_request.pose_stamped.header.frame_id = self._params.robot.base_link
        request.ik_request.pose_stamped.header.stamp = (
            self._node.get_clock().now().to_msg()
        )
        request.ik_request.pose_stamped.pose.position.x = float(position[0])
        request.ik_request.pose_stamped.pose.position.y = float(position[1])
        request.ik_request.pose_stamped.pose.position.z = float(position[2])
        request.ik_request.pose_stamped.pose.orientation.x = float(quat_xyzw[0])
        request.ik_request.pose_stamped.pose.orientation.y = float(quat_xyzw[1])
        request.ik_request.pose_stamped.pose.orientation.z = float(quat_xyzw[2])
        request.ik_request.pose_stamped.pose.orientation.w = float(quat_xyzw[3])
        request.ik_request.robot_state.joint_state.name = list(
            self._params.robot.joints
        )
        request.ik_request.robot_state.joint_state.position = [
            float(value) for value in start_positions
        ]
        request.ik_request.robot_state.is_diff = False

        future = self._ik_client.call_async(request)
        deadline = time.monotonic() + self._params.grasp.ik.timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return -102
        return int(future.result().error_code.val)

    def compute_ik(
        self,
        position: Vec3,
        quat_xyzw: Quat,
        start_positions: Optional[Sequence[float]] = None,
    ) -> Optional[List[float]]:
        """Решить IK для одной точки; вернуть позиции суставов или None.

        По умолчанию (`grasp.ik.use_service: true`) вызывается сервис
        `compute_ik` напрямую — он позволяет выключить проверку коллизий,
        которая у `pymoveit2.compute_ik()` включена жёстко и ломает
        пред-проверку точки grasp, намеренно входящей в объект.
        """
        if self._params.grasp.ik.use_service:
            return self._compute_ik_via_service(position, quat_xyzw, start_positions)
        return self._compute_ik_via_pymoveit2(position, quat_xyzw, start_positions)

    def _compute_ik_via_pymoveit2(
        self,
        position: Vec3,
        quat_xyzw: Quat,
        start_positions: Optional[Sequence[float]],
    ) -> Optional[List[float]]:
        """Вариант через `moveit.compute_ik()` (с проверкой коллизий)."""
        joint_names = self._params.robot.joints
        ik_link = self._params.robot.ik_link or None
        compute = getattr(self._moveit.moveit2, "compute_ik", None)
        if not callable(compute):
            return self._compute_ik_via_service(position, quat_xyzw, start_positions)
        try:
            joint_state = compute(
                position=tuple(float(value) for value in position),
                quat_xyzw=tuple(float(value) for value in quat_xyzw),
                ik_link_name=ik_link,
                start_joint_state=(
                    list(start_positions) if start_positions is not None else None
                ),
                wait_for_server_timeout_sec=self._params.grasp.ik.server_timeout_sec,
                timeout_sec=self._params.grasp.ik.timeout_sec,
            )
        except TypeError:
            joint_state = compute(
                position=tuple(float(value) for value in position),
                quat_xyzw=tuple(float(value) for value in quat_xyzw),
            )
        return self._joint_positions(joint_state, joint_names)

    def _compute_ik_via_service(
        self,
        position: Vec3,
        quat_xyzw: Quat,
        start_positions: Optional[Sequence[float]],
    ) -> Optional[List[float]]:
        """Прямой вызов сервиса `moveit_msgs/srv/GetPositionIK`."""
        if self._node is None:
            raise RuntimeError(
                "Планировщик создан без ноды: нельзя вызвать сервис IK"
            )
        from moveit_msgs.srv import GetPositionIK

        if self._ik_client is None:
            self._ik_client = self._node.create_client(
                GetPositionIK, "compute_ik"
            )
        if not self._ik_client.wait_for_service(
            timeout_sec=self._params.grasp.ik.server_timeout_sec
        ):
            return None

        request = GetPositionIK.Request()
        request.ik_request.group_name = self._params.robot.group_name
        ik_link = self._params.robot.ik_link
        if ik_link:
            request.ik_request.ik_link_name = ik_link
        request.ik_request.avoid_collisions = bool(
            self._params.grasp.ik.avoid_collisions
        )
        self._apply_solver_timeout(request)
        request.ik_request.pose_stamped.header.frame_id = self._params.robot.base_link
        request.ik_request.pose_stamped.header.stamp = (
            self._node.get_clock().now().to_msg()
        )
        request.ik_request.pose_stamped.pose.position.x = float(position[0])
        request.ik_request.pose_stamped.pose.position.y = float(position[1])
        request.ik_request.pose_stamped.pose.position.z = float(position[2])
        request.ik_request.pose_stamped.pose.orientation.x = float(quat_xyzw[0])
        request.ik_request.pose_stamped.pose.orientation.y = float(quat_xyzw[1])
        request.ik_request.pose_stamped.pose.orientation.z = float(quat_xyzw[2])
        request.ik_request.pose_stamped.pose.orientation.w = float(quat_xyzw[3])

        start = list(start_positions) if start_positions is not None else None
        if start is None or len(start) != len(self._params.robot.joints):
            start = self._start_state()
        request.ik_request.robot_state.joint_state.name = list(
            self._params.robot.joints
        )
        request.ik_request.robot_state.joint_state.position = [float(v) for v in start]
        request.ik_request.robot_state.is_diff = False

        future = self._ik_client.call_async(request)
        deadline = time.monotonic() + self._params.grasp.ik.timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return None
        response = future.result()
        if response.error_code.val != IK_SUCCESS_CODE:
            self.last_ik_error = (
                int(response.error_code.val),
                str(response.error_code),
            )
            return None
        return self._joint_positions(
            response.solution.joint_state, self._params.robot.joints
        )

    def _compute_fk(
        self, start_positions: Sequence[float]
    ) -> Optional[Tuple[Vec3, Quat]]:
        """Прямая кинематика: позиции суставов -> поза ee в `base_link`."""
        if self._node is None:
            return None
        from moveit_msgs.srv import GetPositionFK

        if self._fk_client is None:
            self._fk_client = self._node.create_client(GetPositionFK, "compute_fk")
        if not self._fk_client.wait_for_service(
            timeout_sec=self._params.grasp.ik.server_timeout_sec
        ):
            return None

        request = GetPositionFK.Request()
        request.header.frame_id = self._params.robot.base_link
        request.header.stamp = self._node.get_clock().now().to_msg()
        request.fk_link_names = [self._params.robot.ee_link]
        request.robot_state.joint_state.name = list(self._params.robot.joints)
        request.robot_state.joint_state.position = [float(v) for v in start_positions]
        request.robot_state.is_diff = False

        future = self._fk_client.call_async(request)
        deadline = time.monotonic() + self._params.grasp.ik.timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return None
        response = future.result()
        if not response.pose_stamped:
            return None
        pose = response.pose_stamped[0].pose
        position = (
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
        )
        quat = (
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        )
        return position, quat

    def _joint_positions(self, joint_state, joint_names: Sequence[str]):
        """Достать позиции суставов руки из JointState (или None)."""
        if joint_state is None:
            return None
        names = list(getattr(joint_state, "name", []) or [])
        positions = list(getattr(joint_state, "position", []) or [])
        if not names:
            return [float(value) for value in positions] if positions else None
        by_name = dict(zip(names, positions))
        try:
            return [float(by_name[name]) for name in joint_names]
        except KeyError:
            return None

    def _current_positions(self) -> Optional[List[float]]:
        """Текущие позиции суставов руки (для старта IK и оценки стоимости)."""
        for source in (
            self._joint_state_msg,
            getattr(self._moveit.moveit2, "joint_state", None),
        ):
            positions = self._joint_positions(source, self._params.robot.joints)
            if positions is not None:
                return positions
        return None

    def _start_state(self) -> List[float]:
        """Стартовая конфигурация для IK-запроса.

        MoveIt не принимает пустой `robot_state`: без явных позиций суставов
        сервис отвечает NO_IK_SOLUTION. Если /joint_states ещё не пришёл,
        берём нулевую конфигурацию (home) — она валидна и лучше пустоты.
        """
        positions = self._current_positions()
        if positions is not None and len(positions) == len(self._params.robot.joints):
            return positions
        if not self._start_state_warned:
            self._start_state_warned = True
            names = list(getattr(self._joint_state_msg, "name", []) or [])
            if names:
                self._log(
                    "⚠️ В /joint_states нет суставов руки "
                    f"{self._params.robot.joints}: пришли {names[:12]}"
                )
            else:
                self._log(
                    "⚠️ Нет /joint_states для старта IK — использую home (нули). "
                    "Решения могут быть хуже, чем от текущей позы."
                )
        return [0.0] * len(self._params.robot.joints)

    def _rank(self, candidates: List[GraspCandidate]) -> None:
        """Проставить стоимости: отклонение от прямого курса + ход суставов.

        Когда задана цель постановки, в стоимость добавляется проход кисти от
        точки захвата до `place`: иначе выбирается подход, формально годный,
        но требующий длинного переноса объекта над столом.
        """
        weight = self._params.grasp.joint_deviation_weight
        carry_weight = self._params.grasp.carry_weight
        current = self._current_positions()
        for candidate in candidates:
            if not candidate.valid:
                candidate.cost = math.inf
                continue
            solution = candidate.solution(GRASP)
            deviation = 0.0
            if current is not None and solution is not None and len(solution) == len(current):
                deviation = math.sqrt(
                    sum((target - start) ** 2 for target, start in zip(solution, current))
                )
            carry = self._carry_distance(candidate)
            candidate.cost = (
                abs(candidate.delta_deg)
                + weight * deviation
                + carry_weight * carry
            )

    def _carry_distance(self, candidate: GraspCandidate) -> float:
        """Евклидов путь кисти от точки захвата до точки постановки."""
        place = candidate.ik.get(PLACE)
        grasp = candidate.ik.get(GRASP)
        if place is None or grasp is None:
            return 0.0
        place_waypoint = candidate.waypoint(PLACE)
        grasp_waypoint = candidate.waypoint(GRASP)
        return math.sqrt(
            sum(
                (target - source) ** 2
                for target, source in zip(place_waypoint.position, grasp_waypoint.position)
            )
        )

    # ------------------------------------------------------------------
    # Отладочные маркеры
    # ------------------------------------------------------------------

    def _approach_marker(
        self, index: int, candidate: GraspCandidate, stamp, valid: bool
    ):
        """Стрелка подхода: от `pre_grasp` к `grasp`."""
        from builtin_interfaces.msg import Duration
        from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
        from std_msgs.msg import ColorRGBA, Header
        from visualization_msgs.msg import Marker

        pre = candidate.waypoint(PRE_GRASP)
        grasp = candidate.waypoint(GRASP)
        direction = tuple(
            target - source for target, source in zip(grasp.position, pre.position)
        )
        length = math.sqrt(sum(value * value for value in direction)) or 1.0
        midpoint = tuple(
            (source + target) * 0.5 for source, target in zip(pre.position, grasp.position)
        )
        color = (
            ColorRGBA(r=0.1, g=0.9, b=0.2, a=0.9)
            if valid
            else ColorRGBA(r=0.9, g=0.1, b=0.1, a=0.9)
        )
        header = Header()
        header.frame_id = self._params.robot.base_link
        header.stamp = stamp
        return Marker(
            header=header,
            ns="grasp_candidates",
            id=index,
            type=Marker.ARROW,
            action=Marker.ADD,
            lifetime=Duration(sec=0, nanosec=0),
            pose=Pose(
                position=Point(x=midpoint[0], y=midpoint[1], z=midpoint[2]),
                orientation=Quaternion(
                    x=grasp.quat_xyzw[0],
                    y=grasp.quat_xyzw[1],
                    z=grasp.quat_xyzw[2],
                    w=grasp.quat_xyzw[3],
                ),
            ),
            scale=Vector3(x=0.02, y=0.02, z=max(length, 0.01)),
            color=color,
        )