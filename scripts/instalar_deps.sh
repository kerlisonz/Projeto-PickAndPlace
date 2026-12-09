#!/usr/bin/env bash
# Verifica/instala apenas os pacotes básicos do ROS 2 (sem MoveIt 2, sem Gazebo).
# Uso (WSL2 / Ubuntu): ./scripts/instalar_deps.sh
set -e

if [ -n "${ROS_DISTRO_NAME:-}" ]; then
  DISTRO="$ROS_DISTRO_NAME"
elif [ -n "${ROS_DISTRO:-}" ]; then
  DISTRO="$ROS_DISTRO"
else
  DISTRO="$(ls /opt/ros 2>/dev/null | head -n 1)"
fi

if [ -z "$DISTRO" ]; then
  echo "ERRO: Nenhuma instalação ROS 2 encontrada em /opt/ros."
  exit 1
fi

echo ">> Distro detectada: $DISTRO"
echo ">> Instalando pacotes básicos (robot-state-publisher, rviz2, rqt-graph)..."
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  "ros-$DISTRO-robot-state-publisher" \
  "ros-$DISTRO-rviz2" \
  "ros-$DISTRO-rqt-graph" || true

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT/ros2_ws"
source "/opt/ros/$DISTRO/setup.bash"
colcon build --symlink-install --packages-select pick_place_demo
echo ">> Pronto! Rode: ./scripts/rodar_demo.sh"
