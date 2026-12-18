#!/bin/bash
# ==============================================================================
# AGV ROS 1 RViz + Control Panel — 1-Command Portable Installer & Launcher
# Works on Ubuntu 20.04 / 22.04 / 24.04 (NO sudo required, 100% isolated from
# ROS 2 or other system projects inside ~/.local/agv_rviz_env).
#
# Usage:
#   ./setup_and_run_rviz.sh [PI_IP]     (default PI_IP = 192.168.60.10 via Hotspot)
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PI_IP="${1:-192.168.60.10}"
MAMBA_ROOT="$HOME/.local/agv_rviz_env"
ENV_DIR="$MAMBA_ROOT/envs/rviz_noetic"

# --- 1. First-time isolated installation (skipped automatically on future runs) ---
if [ ! -x "$ENV_DIR/bin/rviz" ]; then
  echo "============================================================"
  echo " Lan dau chay: Dang cai dat RViz ROS 1 co lap (~450MB tai)..."
  echo " Thu muc cai dat: $MAMBA_ROOT (khong can sudo, khong anh huong he thong)"
  echo "============================================================"
  mkdir -p "$MAMBA_ROOT/bin"
  if [ ! -x "$MAMBA_ROOT/bin/micromamba" ]; then
    curl -Ls https://micro.mamba.pm/api/micromamba/linux-64/latest \
      | tar -xvj -C "$MAMBA_ROOT/bin" --strip-components=1 bin/micromamba
  fi
  MAMBA_ROOT_PREFIX="$MAMBA_ROOT" "$MAMBA_ROOT/bin/micromamba" create -n rviz_noetic -y \
    -c robostack-staging -c conda-forge --no-channel-priority \
    ros-noetic-rviz python=3.9
  MAMBA_ROOT_PREFIX="$MAMBA_ROOT" "$MAMBA_ROOT/bin/micromamba" clean -a -y
fi

# --- 2. Apply Mesa GLSL binding fix for Ubuntu 22.04/24.04 /map & Costmap rendering ---
FRAG="$ENV_DIR/share/rviz/ogre_media/materials/glsl120/indexed_8bit_image.frag"
if [ -f "$FRAG" ] && ! grep -q "GL_ARB_shading_language_420pack" "$FRAG"; then
  sed -i 's/^#version 120/#version 120\n#extension GL_ARB_shading_language_420pack : enable/' "$FRAG"
  sed -i 's/^uniform sampler2D eight_bit_image;/layout(binding = 0) uniform sampler2D eight_bit_image;/' "$FRAG"
  sed -i 's/^uniform sampler1D palette;/layout(binding = 1) uniform sampler1D palette;/' "$FRAG"
fi

# --- 3. Create Desktop shortcut for 1-click launch on future runs ---
if [ -d "$HOME/Desktop" ] && [ ! -f "$HOME/Desktop/AGV_RViz.desktop" ]; then
  cat << EOF > "$HOME/Desktop/AGV_RViz.desktop"
[Desktop Entry]
Type=Application
Name=AGV RViz Control
Comment=Mo RViz 3D va Bang dieu khien xe tu hanh AGV
Exec="$SCRIPT_DIR/setup_and_run_rviz.sh" $PI_IP
Terminal=false
Categories=Development;Robotics;
EOF
  chmod +x "$HOME/Desktop/AGV_RViz.desktop"
  echo "Da tao bieu tuong mo nhanh tren Desktop: AGV_RViz.desktop"
fi

# --- 4. Clean ROS environment & launch RViz + AGV Control Panel ---
if ! ping -c 1 -W 1 "$PI_IP" >/dev/null 2>&1; then
  echo "Canh bao: Chua ping duoc toi Pi ($PI_IP)."
  echo "  -> Hay bat Hotspot bang lenh: $SCRIPT_DIR/hotspot_on.sh"
  echo "  -> Hoac truyen IP khac neu dung Wi-Fi router: $0 192.168.1.161"
fi

LAPTOP_IP=$(ip route get "$PI_IP" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") {print $(i+1); exit}}')
if [ -z "$LAPTOP_IP" ]; then
  LAPTOP_IP=$(hostname -I | awk '{print $1}')
fi

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_DOMAIN_ID PYTHONPATH LD_LIBRARY_PATH CMAKE_PREFIX_PATH

export MAMBA_ROOT_PREFIX="$MAMBA_ROOT"
export CONDA_PREFIX="$ENV_DIR"
export PATH="$ENV_DIR/bin:/usr/bin:/bin"
export CMAKE_PREFIX_PATH="$ENV_DIR"
export LD_LIBRARY_PATH="$ENV_DIR/lib"
export ROS_PACKAGE_PATH="$ENV_DIR/share"

if [ -f "$ENV_DIR/etc/conda/activate.d/ros-noetic-catkin_activate.sh" ]; then
  source "$ENV_DIR/etc/conda/activate.d/ros-noetic-catkin_activate.sh"
fi

export ROS_MASTER_URI="http://${PI_IP}:11311"
export ROS_IP="$LAPTOP_IP"
export AGV_WEB_URL="http://${PI_IP}:8080"
export QT_QPA_PLATFORM=xcb
export LIBGL_ALWAYS_INDIRECT=0

echo "=== AGV ROS 1 RViz ==="
echo "  Pi Master : $ROS_MASTER_URI"
echo "  Client IP : $ROS_IP"
echo "  Web Map   : $AGV_WEB_URL"

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM

"$ENV_DIR/bin/python" "$SCRIPT_DIR/agv_rviz_dock.py" >/tmp/agv_dock.log 2>&1 &
PIDS+=($!)

exec "$ENV_DIR/bin/rviz" -d "$SCRIPT_DIR/agv_nav.rviz"
