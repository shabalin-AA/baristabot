#!/bin/bash
# Настройка окружения для Baristabot
# Работает на: Docker, ВМ, прод-хост
# Идемпотентный: можно запускать повторно

set -euo pipefail

# Цвета для вывода
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

log_info() { echo -e "${GREEN}[INFO]${NC} $1"; }
log_warn() { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error() { echo -e "${RED}[ERROR]${NC} $1"; }

# Проверка прав
if [[ $EUID -ne 0 ]]; then
    log_error "Скрипт требует sudo. Запустите: sudo $0"
    exit 1
fi

# Директория проекта (родительская для scripts/)
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE_DIR="$PROJECT_DIR/ros_ws"

log_info "Директория проекта: $PROJECT_DIR"
log_info "ROS workspace: $WORKSPACE_DIR"

# ============================================================================
# Шаг 1: Установка ROS 2 Humble (если не установлен)
# ============================================================================
log_info "Шаг 1/7: Проверка ROS 2 Humble..."

if [[ -f /opt/ros/humble/setup.bash ]]; then
    log_info "ROS 2 Humble уже установлен"
else
    log_info "Установка ROS 2 Humble..."
    
    # Добавление ROS apt репозитория
    apt update && apt install -y curl gnupg lsb-release
    
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | \
        tee /etc/apt/sources.list.d/ros2.list > /dev/null
    
    apt update
    
    # Установка ROS Humble Desktop (включает base, rviz, moveit базовые пакеты)
    DEBIAN_FRONTEND=noninteractive apt install -y ros-humble-desktop ros-dev-tools
    
    log_info "ROS 2 Humble установлен"
fi

# Источник ROS для текущей сессии
source /opt/ros/humble/setup.bash

# ============================================================================
# Шаг 2: Установка MoveIt и контроллеров
# ============================================================================
log_info "Шаг 2/7: Установка MoveIt и ros2_control..."

MOVEIT_PACKAGES=(
    ros-humble-moveit
    ros-humble-moveit-planners
    ros-humble-moveit-ros-move-group
    ros-humble-moveit-ros-visualization
    ros-humble-moveit-configs-utils
    ros-humble-moveit-simple-controller-manager
    ros-humble-controller-manager
    ros-humble-joint-state-broadcaster
    ros-humble-joint-trajectory-controller
    ros-humble-gripper-controllers
    ros-humble-hardware-interface
)

for pkg in "${MOVEIT_PACKAGES[@]}"; do
    if dpkg -l "$pkg" 2>/dev/null | grep -q "^ii"; then
        log_info "  $pkg уже установлен"
    else
        log_info "  Установка $pkg..."
        DEBIAN_FRONTEND=noninteractive apt install -y "$pkg" || {
            log_error "Не удалось установить $pkg"
            exit 1
        }
    fi
done

# ============================================================================
# Шаг 3: Установка Python инструментов
# ============================================================================
log_info "Шаг 3/7: Установка Python инструментов..."

PYTHON_PACKAGES=(
    ros-humble-pymoveit2
)

for pkg in "${PYTHON_PACKAGES[@]}"; do
    if dpkg -l "$pkg" 2>/dev/null | grep -q "^ii"; then
        log_info "  $pkg уже установлен"
    else
        log_info "  Установка $pkg..."
        DEBIAN_FRONTEND=noninteractive apt install -y "$pkg" || {
            log_error "Не удалось установить $pkg"
            exit 1
        }
    fi
done

# ============================================================================
# Шаг 4: Создание ROS workspace и клонирование репозиториев
# ============================================================================
log_info "Шаг 4/7: Настройка ROS workspace..."

mkdir -p "$WORKSPACE_DIR/src"
cd "$WORKSPACE_DIR"

REPOS=(
    "https://github.com/enactic/openarm_ros2.git"
    "https://github.com/enactic/openarm_description.git"
    "https://github.com/enactic/openarm_mujoco.git"
    "https://github.com/ros-controls/mujoco_ros2_control.git"
)

for repo in "${REPOS[@]}"; do
    repo_name=$(basename "$repo" .git)
    if [[ -d "src/$repo_name" ]]; then
        log_info "  $repo_name уже клонирован"
    else
        log_info "  Клонирование $repo_name..."
        git clone --depth=1 "$repo" "src/$repo_name" || {
            log_error "Не удалось клонировать $repo"
            exit 1
        }
    fi
done

# ============================================================================
# Шаг 5: Установка зависимостей через rosdep
# ============================================================================
log_info "Шаг 5/7: Установка зависимостей через rosdep..."

if ! command -v rosdep &> /dev/null; then
    log_error "rosdep не найден. Убедитесь, что ros-dev-tools установлен."
    exit 1
fi

# Инициализация rosdep (если не инициализирован)
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    log_info "  Инициализация rosdep..."
    rosdep init || log_warn "  rosdep init failed (возможно, уже инициализирован)"
fi

rosdep update
rosdep install --from-paths src --ignore-src -r -y || {
    log_error "Не удалось установить зависимости через rosdep"
    exit 1
}

# ============================================================================
# Шаг 6: Сборка ROS пакетов
# ============================================================================
log_info "Шаг 6/7: Сборка ROS пакетов..."

source /opt/ros/humble/setup.bash

colcon build --symlink-install || {
    log_error "colcon build failed"
    exit 1
}

log_info "Сборка завершена"

# ============================================================================
# Шаг 7: Установка Python зависимостей
# ============================================================================
log_info "Шаг 7/7: Установка Python зависимостей..."

# mujoco и numpy для openarm_mujoco
pip3 install --break-system-packages mujoco numpy || {
    log_warn "Не удалось установить mujoco/numpy через pip3 (возможно, уже установлены)"
}

# ============================================================================
# Настройка окружения
# ============================================================================
log_info "Настройка окружения..."

# Добавление source в .bashrc (если ещё не добавлено)
BASHRC="$HOME/.bashrc"
if ! grep -q "ros_ws/install/setup.bash" "$BASHRC" 2>/dev/null; then
    echo "" >> "$BASHRC"
    echo "# Baristabot ROS workspace" >> "$BASHRC"
    echo "source /opt/ros/humble/setup.bash" >> "$BASHRC"
    echo "source $WORKSPACE_DIR/install/setup.bash" >> "$BASHRC"
    echo "export PYTHONPATH=$WORKSPACE_DIR/src:\$PYTHONPATH" >> "$BASHRC"
    log_info "Добавлено в $BASHRC"
fi

# ============================================================================
# Готово
# ============================================================================
log_info "=========================================="
log_info "✅ Окружение настроено!"
log_info "=========================================="
log_info ""
log_info "Следующие шаги:"
log_info "  1. Перезагрузите терминал или: source ~/.bashrc"
log_info "  2. Запустите MoveIt: ./scripts/start-rviz.sh"
log_info "  3. Запустите киоск: ./scripts/demo-kiosk.sh"
log_info ""
log_info "Проверка: ./scripts/check-ros.sh"
