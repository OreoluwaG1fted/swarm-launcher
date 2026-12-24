#!/bin/bash
# Swarm Launcher installer. Supports Ubuntu 24.04 (ROS 2 Jazzy + Gazebo Harmonic), on WSL2 or native Linux.
# usage: ./install.sh [--no-ardupilot] [--no-lidar] [--no-windows] [--sync-only]
#   --no-ardupilot  skip ArduPilot, the Gazebo plugin and their builds
#   --no-lidar      skip the lidar and SLAM packages
#   --no-windows    skip the Windows side (launcher, Python, WSL networking)
#   --sync-only     only copy the scripts and launcher from this folder, install nothing
set -euo pipefail

WITH_ARDUPILOT=1; WITH_LIDAR=1; WITH_WINDOWS=1; SYNC_ONLY=0
for a in "$@"; do
  case "$a" in
    --no-ardupilot) WITH_ARDUPILOT=0 ;;
    --no-lidar) WITH_LIDAR=0 ;;
    --no-windows) WITH_WINDOWS=0 ;;
    --sync-only) SYNC_ONLY=1 ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    *) echo "unknown option: $a"; exit 1 ;;
  esac
done

REPO="$(cd "$(dirname "$0")" && pwd)"
CONF_DIR="$HOME/.config/swarm-launcher"
CONF="$CONF_DIR/config.env"
WS="$HOME/swarm_ws"
mkdir -p "$CONF_DIR"
[ -f "$CONF" ] || cp "$REPO/config.example.env" "$CONF"
. "$CONF"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
IS_WSL=0
grep -qi microsoft /proc/version 2>/dev/null && IS_WSL=1
NEED_RESTART=0
step() { printf '\n==> %s\n' "$*"; }

sync_files() {
  step "Copying the launcher scripts to $WS/scripts"
  mkdir -p "$WS"/{scripts,logs,control,scenarios,shapes,maps,src}
  cp -a "$REPO/scripts/." "$WS/scripts/"
  chmod +x "$WS"/scripts/*.sh
  if [ "$IS_WSL" = 1 ] && [ "$WITH_WINDOWS" = 1 ]; then
    DESK=$(wslpath "$(powershell.exe -NoProfile -Command "[Environment]::GetFolderPath('Desktop')" | tr -d '\r')")
    cp "$REPO"/launcher/*.pyw "$DESK/"
    echo "Launcher and Show Studio copied to $DESK"
  fi
}

if [ "$SYNC_ONLY" = 1 ]; then sync_files; exit 0; fi

. /etc/os-release
if [ "${ID:-}" != "ubuntu" ] || [ "${VERSION_ID:-}" != "24.04" ]; then
  echo "This installer supports Ubuntu 24.04 only (ROS 2 Jazzy + Gazebo Harmonic)."
  echo "Detected: ${PRETTY_NAME:-unknown}. Run scripts/doctor.sh to see what this system has."
  exit 1
fi
if [ "$(id -u)" -eq 0 ]; then echo "Run this as a normal user, not root."; exit 1; fi

step "System packages"
sudo apt-get update
sudo apt-get install -y software-properties-common curl wget gnupg lsb-release git build-essential cmake python3-pip python3-numpy
sudo add-apt-repository -y universe

step "ROS 2 Jazzy"
if [ ! -d /opt/ros/jazzy ]; then
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${UBUNTU_CODENAME:-$VERSION_CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
  sudo apt-get update
fi
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-tf2-ros

step "Gazebo Harmonic"
if ! dpkg -s gz-harmonic >/dev/null 2>&1; then
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
  sudo apt-get update
  sudo apt-get install -y gz-harmonic
fi

if [ "$WITH_LIDAR" = 1 ]; then
  step "Lidar and SLAM packages"
  sudo apt-get install -y ros-jazzy-slam-toolbox ros-jazzy-ros-gz-bridge
fi

step "Python packages for the ROS-side scripts"
/usr/bin/python3 -m pip install --user --break-system-packages pymavlink

if [ "$WITH_ARDUPILOT" = 1 ]; then
  step "ArduPilot"
  if [ ! -d "$ARDUPILOT_DIR/.git" ]; then
    git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_DIR"
  fi
  if [ -n "${ARDUPILOT_REF:-}" ]; then
    git -C "$ARDUPILOT_DIR" checkout "$ARDUPILOT_REF"
    git -C "$ARDUPILOT_DIR" submodule update --init --recursive
  fi
  if [ ! -f "$HOME/venv-ardupilot/bin/activate" ]; then
    (cd "$ARDUPILOT_DIR" && Tools/environment_install/install-prereqs-ubuntu.sh -y)
  fi
  if [ ! -f "$HOME/venv-ardupilot/bin/activate" ]; then
    echo "ArduPilot's prerequisites did not create ~/venv-ardupilot. See the ArduPilot setup guide, then run this again."
    exit 1
  fi
  if [ "$ARDUPILOT_DIR" != "$HOME/ardupilot" ] && [ ! -e "$HOME/ardupilot" ]; then
    ln -s "$ARDUPILOT_DIR" "$HOME/ardupilot"
  fi
  step "Building the ArduPilot simulator (takes a while)"
  (cd "$ARDUPILOT_DIR" && . "$HOME/venv-ardupilot/bin/activate" && ./waf configure --board sitl && ./waf copter)

  step "ArduPilot Gazebo plugin"
  sudo apt-get install -y libgz-sim8-dev rapidjson-dev libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl
  mkdir -p "$WS/src"
  if [ ! -d "$WS/src/ardupilot_gazebo/.git" ]; then
    git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$WS/src/ardupilot_gazebo"
  fi
  if [ -n "${PLUGIN_REF:-}" ]; then git -C "$WS/src/ardupilot_gazebo" checkout "$PLUGIN_REF"; fi
  mkdir -p "$WS/src/ardupilot_gazebo/build"
  (cd "$WS/src/ardupilot_gazebo/build" && cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo && make -j"$(nproc)")
  W="$WS/src/ardupilot_gazebo/worlds"
  if [ ! -f "$W/iris_ardupilot.sdf" ]; then
    sed 's#model://iris_with_gimbal#model://iris_with_ardupilot#' "$W/iris_runway.sdf" > "$W/iris_ardupilot.sdf"
    echo "created worlds/iris_ardupilot.sdf from iris_runway.sdf"
  fi
fi

if [ "$IS_WSL" = 1 ] && [ "$WITH_WINDOWS" = 1 ]; then
  step "Windows side: networking and Python"
  WINHOME=$(wslpath "$(cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')")
  WCFG="$WINHOME/.wslconfig"
  if ! grep -qsi "networkingMode" "$WCFG"; then
    if grep -qs '^\[wsl2\]' "$WCFG"; then
      sed -i 's/^\(\[wsl2\].*\)$/\1\nnetworkingMode=mirrored/' "$WCFG"
    else
      printf '\n[wsl2]\nnetworkingMode=mirrored\n' >> "$WCFG"
    fi
    NEED_RESTART=1
    echo "enabled WSL mirrored networking"
  fi
  if ! powershell.exe -NoProfile -Command "python --version" 2>&1 | grep -q "Python 3"; then
    powershell.exe -NoProfile -Command "winget install --id Python.Python.3.12 -e --silent --accept-package-agreements --accept-source-agreements"
  fi
fi

sync_files

step "Setup check"
"$WS/scripts/doctor.sh" || true
if [ "$NEED_RESTART" = 1 ]; then
  echo
  echo "IMPORTANT: run  wsl --shutdown  in PowerShell once, so the networking change takes effect."
fi
echo
echo "Done. Open the launcher from your Desktop (SwarmLauncher.pyw)."
