#!/usr/bin/env bash
# Sobe a demo de Pick-and-Place (ROS 2 puro + URDF + RViz2) no WSL2 ou Linux.
# Uso:
#   ./scripts/rodar_demo.sh
#   ./scripts/rodar_demo.sh --software-gl   # caso o RViz abra com tela preta
#   ./scripts/rodar_demo.sh --rebuild       # força recompilar o pacote
set -e

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WS_DIR="$REPO_ROOT/ros2_ws"

# Detecta automaticamente a distro instalada em /opt/ros se ROS_DISTRO não estiver definido
if [ -n "${ROS_DISTRO_NAME:-}" ]; then
  DISTRO="$ROS_DISTRO_NAME"
elif [ -n "${ROS_DISTRO:-}" ]; then
  DISTRO="$ROS_DISTRO"
else
  DISTRO="$(ls /opt/ros 2>/dev/null | head -n 1)"
fi

if [ -z "$DISTRO" ] || [ ! -f "/opt/ros/$DISTRO/setup.bash" ]; then
  echo "ERRO: ROS 2 não encontrado em /opt/ros. Defina ROS_DISTRO_NAME ou carregue o ambiente."
  exit 1
fi

REBUILD=0
LAUNCH_ARGS=()
for arg in "$@"; do
  case "$arg" in
    --software-gl) export LIBGL_ALWAYS_SOFTWARE=1 ;;
    --rebuild) REBUILD=1 ;;
    --no-loop) LAUNCH_ARGS+=("auto_loop:=false") ;;
    --no-rviz) LAUNCH_ARGS+=("use_rviz:=false") ;;
    *) LAUNCH_ARGS+=("$arg") ;;
  esac
done

source "/opt/ros/$DISTRO/setup.bash"

if [ "$REBUILD" -eq 1 ] || [ ! -f "$WS_DIR/install/setup.bash" ]; then
  echo ">> Compilando pacote pick_place_demo (Python puro)..."
  (cd "$WS_DIR" && colcon build --symlink-install --packages-select pick_place_demo)
fi

source "$WS_DIR/install/setup.bash"
echo ">> Subindo demo Pick-and-Place (distro: $DISTRO)..."
ros2 launch pick_place_demo pick_place.launch.py "${LAUNCH_ARGS[@]}"
