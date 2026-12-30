"""Загрузка параметров захвата из централизованного `config/grasp_params.yaml`.

Единственная точка доступа к константам пайплайна Pick & Place: модули
`scene_manager`, `grasp_planner`, `gripper` и `action_executor` не содержат
захардкоженных имён линков, суставов и геометрических смещений.

Все значения, содержащие подстановку `{arm}`, раскрываются из `robot.arm`.

Поиск конфига (по приоритету):
  1. аргумент `path`, переданный в `load_params()`;
  2. переменная окружения `BARISTA_GRASP_CONFIG` — для развёртывания вне
     исходников;
  3. пакет `robot` или `barista_config` через `ament_index` — если конфиг
     когда-нибудь положат в `share/`;
  4. корень репозитория: `<repo>/config/grasp_params.yaml`, где `<repo>`
     вычисляется от расположения этого модуля. Путь берётся через `realpath`,
     поэтому он верен и при `colcon build --symlink-install`, когда модуль в
     `install/` — симлинк на исходник.

Конфиг намерен не копируется в пакет: единственный источник констант —
`<repo>/config/grasp_params.yaml` ( централизованная конфигурация проекта).
Хардкоженных абсолютных путей (`/home/...`) в модуле нет.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple

import yaml

CONFIG_FILE = "grasp_params.yaml"

# Переопределение пути к конфигу без правки кода: удобно, когда пакет
# установлен в install/ без --symlink-install и эвристика ниже не срабатывает.
CONFIG_ENV_VAR = "BARISTA_GRASP_CONFIG"

# app/robot/robot/config_loader.py -> app/robot -> app -> <repo>
# realpath, а не abspath: при `colcon build --symlink-install` модуль в
# install/robot/lib/.../site-packages/robot/ — симлинк на исходник, и abspath
# вернул бы путь внутри install/, где конфига нет.
_REPO_ROOT = os.path.dirname(
    os.path.dirname(
        os.path.dirname(
            os.path.dirname(os.path.realpath(os.path.abspath(__file__)))
        )
    )
)
_REPO_CONFIG_PATH = os.path.join(_REPO_ROOT, "config", CONFIG_FILE)

# Пакеты, внутри которых может лежать конфиг: собственный пакет `robot` и
# отдельный пакет с конфигурацией, если проект когда-нибудь вынесет его в
# `share/` через data_files.
_CONFIG_PACKAGES = ("robot", "barista_config")

DEFAULT_ARM = "left"
VALID_ARMS = ("left", "right")


def _from_package() -> Optional[str]:
    """Путь к конфигу из установленного ROS-пакета, либо None."""
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError:
        return None
    for name in _CONFIG_PACKAGES:
        try:
            share = get_package_share_directory(name)
        except Exception:
            continue
        candidate = os.path.join(share, CONFIG_FILE)
        if os.path.isfile(candidate):
            return candidate
    return None


def resolve_config_path(path: Optional[str] = None) -> str:
    """Определить путь к `grasp_params.yaml`.

    Порядок: явный `path` -> `$BARISTA_GRASP_CONFIG` -> пакет `barista_config`
    -> `<repo>/config/`.
    """
    if path:
        return path
    from_env = os.environ.get(CONFIG_ENV_VAR)
    if from_env:
        return from_env
    packaged = _from_package()
    if packaged is not None:
        return packaged
    return _REPO_CONFIG_PATH


def _sub(value: Any, arm: str) -> Any:
    """Раскрыть подстановку {arm} в строке или рекурсивно в структуре."""
    if isinstance(value, str):
        return value.replace("{arm}", arm)
    if isinstance(value, list):
        return [_sub(item, arm) for item in value]
    if isinstance(value, dict):
        return {key: _sub(item, arm) for key, item in value.items()}
    return value


def _section(data: Mapping[str, Any], name: str) -> Mapping[str, Any]:
    value = data.get(name)
    if not isinstance(value, Mapping):
        raise ValueError(f"В конфиге отсутствует секция '{name}'")
    return value


def _vec(data: Mapping[str, Any], name: str, size: int) -> Tuple[float, ...]:
    raw = data.get(name)
    if not isinstance(raw, Sequence) or isinstance(raw, (str, bytes)) or len(raw) != size:
        raise ValueError(f"Параметр '{name}' должен быть списком из {size} чисел")
    return tuple(float(item) for item in raw)


def _text(data: Mapping[str, Any], name: str) -> str:
    raw = data.get(name)
    if not isinstance(raw, str) or not raw:
        raise ValueError(f"Параметр '{name}' должен быть непустой строкой")
    return raw


def _num(data: Mapping[str, Any], name: str, default: float) -> float:
    raw = data.get(name, default)
    return float(raw)


@dataclass(frozen=True)
class RobotConfig:
    """Фреймы, суставы и линки кисти одной руки."""

    arm: str
    world_frame: str
    base_link: str
    ee_link: str
    group_name: str
    joints: Tuple[str, ...]
    touch_links: Tuple[str, ...]
    # Линк, для которого решается IK. Пустая строка — не передавать
    # ik_link_name вовсе и дать MoveIt взять конечное звено группы самому.
    ik_link: str = ""


@dataclass(frozen=True)
class GripperConfig:
    """Интерфейс гриппера (FollowJointTrajectory)."""

    action: str
    joint: str
    open: float
    cup_closed: float
    powder_closed: float
    duration_sec: float
    server_timeout_sec: float


@dataclass(frozen=True)
class SideConfig:
    """Параметры бокового захвата (SIDE_GRASP)."""

    quat_xyzw: Tuple[float, float, float, float]
    max_delta_deg: float
    step_deg: float


@dataclass(frozen=True)
class TopConfig:
    """Параметры захвата сверху (TOP_GRASP)."""

    quat_xyzw: Tuple[float, float, float, float]
    tcp_offset: float
    max_delta_deg: float
    step_deg: float


@dataclass(frozen=True)
class IkConfig:
    """Параметры сквозной проверки обратной кинематики."""

    use_service: bool
    avoid_collisions: bool
    server_timeout_sec: float
    timeout_sec: float
    # Таймаут внутри move_group: KDL делает одну попытку от сида при 0 и
    # случайные перезапуски, пока не истечёт время.
    solver_timeout_sec: float = 0.5


@dataclass(frozen=True)
class GraspConfig:
    """Геометрия подходов и режимы захвата."""

    tcp_offset: float
    z_bias: float
    pre_grasp_dist: float
    lift_height: float
    side: SideConfig
    top: TopConfig
    ik: IkConfig
    joint_deviation_weight: float
    # Вес длины переноса кисти от точки захвата до точки постановки.
    carry_weight: float = 1.0


@dataclass(frozen=True)
class PlanningConfig:
    """Параметры планирования и исполнения траекторий."""

    max_velocity: float
    max_acceleration: float
    num_planning_attempts: int
    allowed_planning_time: float
    timeout_sec: float
    execution_timeout_sec: float
    cartesian_max_step: float
    cartesian_fraction_threshold: float


@dataclass(frozen=True)
class PlaceConfig:
    """Постановка объекта на место.

    В MuJoCo-сцене стакан — свободное тело без плагина физического захвата:
    `attach` в PlanningScene двигает его только в модели MoveIt. Поэтому после
    открытия гриппера объект доставляется в целевую точку сервисом
    `set_free_joint_state` (аналог Gazebo `set_entity_state`).

    ⚠️ Для реального робота `teleport` должен быть `false` — там объект
    удерживается физически, а сервис `set_free_joint_state` отсутствует.
    """

    teleport: bool
    service: str
    frame: str
    settle_sec: float
    server_timeout_sec: float


@dataclass(frozen=True)
class SceneObjectConfig:
    """Описание объекта сцены в системе координат `frame`."""

    id: str
    type: str
    frame: str
    position: Tuple[float, float, float]
    size: Tuple[float, ...] = ()
    # Куда объект ставится после захвата (в том же `frame`); пусто = не ставить.
    place: Optional[Tuple[float, float, float]] = None


@dataclass(frozen=True)
class DebugConfig:
    """Настройки визуальной отладки в RViz."""

    markers_topic: str
    markers_enabled: bool


@dataclass(frozen=True)
class GraspParams:
    """Полный набор параметров пайплайна."""

    robot: RobotConfig
    gripper: GripperConfig
    grasp: GraspConfig
    planning: PlanningConfig
    scene: Dict[str, SceneObjectConfig]
    debug: DebugConfig
    place: PlaceConfig
    # Путь, из которого реально прочитан конфиг (для логов и диагностики).
    path: str = ""


def _robot_config(raw: Mapping[str, Any], arm: str) -> RobotConfig:
    joints_list = raw.get("joints")
    if not isinstance(joints_list, Sequence) or not joints_list:
        raise ValueError("robot.joints должен быть непустым списком")

    touch_links = raw.get("touch_links")
    if not isinstance(touch_links, Sequence) or not touch_links:
        raise ValueError("robot.touch_links должен быть непустым списком")

    return RobotConfig(
        arm=arm,
        world_frame=_text(raw, "world_frame"),
        base_link=_text(raw, "base_link"),
        ee_link=_text(raw, "ee_link"),
        group_name=_text(raw, "group_name"),
        joints=tuple(str(name) for name in joints_list),
        touch_links=tuple(str(name) for name in touch_links),
        ik_link=str(raw.get("ik_link", "") or ""),
    )


def _grasp_config(raw: Mapping[str, Any]) -> GraspConfig:
    side = _section(raw, "side")
    top = _section(raw, "top")
    ik = _section(raw, "ik")
    return GraspConfig(
        tcp_offset=_num(raw, "tcp_offset", 0.0),
        z_bias=_num(raw, "z_bias", 0.0),
        pre_grasp_dist=_num(raw, "pre_grasp_dist", 0.0),
        lift_height=_num(raw, "lift_height", 0.0),
        side=SideConfig(
            quat_xyzw=_vec(side, "quat_xyzw", 4),
            max_delta_deg=_num(side, "max_delta_deg", 90.0),
            step_deg=_num(side, "step_deg", 10.0),
        ),
        top=TopConfig(
            quat_xyzw=_vec(top, "quat_xyzw", 4),
            tcp_offset=_num(top, "tcp_offset", 0.0),
            max_delta_deg=_num(top, "max_delta_deg", 90.0),
            step_deg=_num(top, "step_deg", 15.0),
        ),
        ik=IkConfig(
            use_service=bool(ik.get("use_service", True)),
            avoid_collisions=bool(ik.get("avoid_collisions", False)),
            server_timeout_sec=_num(ik, "server_timeout_sec", 2.0),
            solver_timeout_sec=_num(ik, "solver_timeout_sec", 0.5),
            timeout_sec=_num(ik, "timeout_sec", 1.0),
        ),
        # Вес лежит в grasp.cost, но старая раскладка (grasp.joint_deviation_weight)
        # тоже принимается, чтобы конфиг не молча игнорировался.
        joint_deviation_weight=_num(
            raw.get("cost", raw), "joint_deviation_weight", 1.0
        ),
        carry_weight=_num(raw.get("cost", raw), "carry_weight", 1.0),
    )


def _planning_config(raw: Mapping[str, Any]) -> PlanningConfig:
    return PlanningConfig(
        max_velocity=_num(raw, "max_velocity", 0.3),
        max_acceleration=_num(raw, "max_acceleration", 0.3),
        num_planning_attempts=int(_num(raw, "num_planning_attempts", 10)),
        allowed_planning_time=_num(raw, "allowed_planning_time", 5.0),
        timeout_sec=_num(raw, "timeout_sec", 10.0),
        execution_timeout_sec=_num(raw, "execution_timeout_sec", 20.0),
        cartesian_max_step=_num(raw, "cartesian_max_step", 0.005),
        cartesian_fraction_threshold=_num(
            raw, "cartesian_fraction_threshold", 0.90
        ),
    )


def _place_config(raw: Optional[Mapping[str, Any]]) -> PlaceConfig:
    section = raw if isinstance(raw, Mapping) else {}
    return PlaceConfig(
        teleport=bool(section.get("teleport", True)),
        service=str(
            section.get("service", "/mujoco_ros2_control_node/set_free_joint_state")
        ),
        frame=str(section.get("frame", "world")),
        settle_sec=_num(section, "settle_sec", 0.2),
        server_timeout_sec=_num(section, "server_timeout_sec", 3.0),
    )


def _scene_config(raw: Mapping[str, Any]) -> Dict[str, SceneObjectConfig]:
    objects: Dict[str, SceneObjectConfig] = {}
    for name, item in raw.items():
        if not isinstance(item, Mapping):
            continue
        obj_type = str(item.get("type", "")).strip().lower()
        if obj_type == "cylinder":
            # SolidPrimitive.CYLINDER ожидает [height, radius].
            size = (_num(item, "height", 0.0), _num(item, "radius", 0.0))
        else:
            size = (
                tuple(float(value) for value in item.get("size", ()))
                if isinstance(item.get("size"), Sequence)
                else ()
            )
        place_raw = item.get("place")
        place = (
            _vec(item, "place", 3)
            if isinstance(place_raw, Sequence) and not isinstance(place_raw, str)
            else None
        )
        objects[str(name)] = SceneObjectConfig(
            id=_text(item, "id"),
            type=obj_type,
            frame=_text(item, "frame"),
            position=_vec(item, "position", 3),
            size=size,
            place=place,
        )
    return objects


def load_params(
    path: Optional[str] = None, arm: Optional[str] = None
) -> GraspParams:
    """Прочитать конфиг и раскрыть подстановки `{arm}`.

    `arm` имеет приоритет над значением `robot.arm` из файла. Путь к файлу
    определяется через `resolve_config_path()`.
    """
    config_path = resolve_config_path(path)
    with open(config_path, "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, Mapping):
        raise ValueError(f"Некорректный конфиг: {config_path}")

    arm = arm or _text(_section(data, "robot"), "arm")
    if arm not in VALID_ARMS:
        raise ValueError(
            f"robot.arm должен быть одним из {VALID_ARMS}, получено '{arm}'"
        )

    resolved = _sub(data, arm)
    robot_raw = _section(resolved, "robot")
    gripper_raw = _section(resolved, "gripper")
    grasp_raw = _section(resolved, "grasp")
    debug_raw = resolved.get("debug")
    if not isinstance(debug_raw, Mapping):
        debug_raw = {}

    return GraspParams(
        robot=_robot_config(robot_raw, arm),
        gripper=GripperConfig(
            action=_text(gripper_raw, "action"),
            joint=_text(gripper_raw, "joint"),
            open=_num(gripper_raw, "open", 0.75),
            cup_closed=_num(gripper_raw, "cup_closed", 0.25),
            powder_closed=_num(gripper_raw, "powder_closed", 0.15),
            duration_sec=_num(gripper_raw, "duration_sec", 1.0),
            server_timeout_sec=_num(gripper_raw, "server_timeout_sec", 3.0),
        ),
        grasp=_grasp_config(grasp_raw),
        planning=_planning_config(_section(resolved, "planning")),
        scene=_scene_config(_section(resolved, "scene")),
        debug=DebugConfig(
            markers_topic=str(debug_raw.get("markers_topic", "/grasp_candidates")),
            markers_enabled=bool(debug_raw.get("markers_enabled", False)),
        ),
        place=_place_config(resolved.get("place")),
        path=config_path,
    )