#!/bin/bash
# Swarm Launcher doctor: shows what is installed and whether the combination is supported.
# usage: doctor.sh [--fix-links]
FIX=0
[ "${1:-}" = "--fix-links" ] && FIX=1
CFG="${SWARM_CONFIG:-$HOME/.config/swarm-launcher/config.env}"
[ -f "$CFG" ] && . "$CFG"
WS="$HOME/swarm_ws"
AP="${ARDUPILOT_DIR:-$HOME/ardupilot}"
VENV="$HOME/venv-ardupilot"
PLUGIN="$WS/src/ardupilot_gazebo"
OKN=0; WARN=0; FAIL=0
ok()   { echo "  [ OK ]  $*"; OKN=$((OKN+1)); }
warn() { echo "  [WARN]  $*"; WARN=$((WARN+1)); }
bad()  { echo "  [FAIL]  $*"; FAIL=$((FAIL+1)); }
section() { echo; echo "== $* =="; }

section "System"
. /etc/os-release
echo "  $PRETTY_NAME"
UBU="$VERSION_ID"
IS_WSL=0
grep -qi microsoft /proc/version 2>/dev/null && IS_WSL=1
if [ "$IS_WSL" = 1 ]; then ok "running inside WSL"; else warn "not inside WSL (the Windows launcher needs WSL)"; fi

section "ROS 2"
DISTROS=$(ls /opt/ros 2>/dev/null | tr '\n' ' ')
ROS=$(ls /opt/ros 2>/dev/null | head -n 1)
if [ -z "$ROS" ]; then
  bad "ROS 2 is not installed (needed for the RViz modes)"
else
  ok "ROS 2 $ROS (installed: $DISTROS)"
  if [ "$(echo $DISTROS | wc -w)" -gt 1 ]; then warn "several ROS versions are installed; the scripts use '$ROS' (the first alphabetically)"; fi
  case "$ROS" in humble) EXP=22.04 ;; jazzy|kilted) EXP=24.04 ;; lyrical) EXP=26.04 ;; *) EXP="" ;; esac
  if [ -n "$EXP" ] && [ "$EXP" != "$UBU" ]; then warn "ROS 2 $ROS is meant for Ubuntu $EXP, this is Ubuntu $UBU"; fi
  . "/opt/ros/$ROS/setup.bash" 2>/dev/null
  for p in rviz2 tf2_ros; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then ok "ROS package $p"; else bad "ROS package $p is missing"; fi
  done
  for p in slam_toolbox ros_gz_bridge; do
    if ros2 pkg prefix "$p" >/dev/null 2>&1; then ok "ROS package $p"; else warn "ROS package $p is missing (only the lidar modes need it)"; fi
  done
  if /usr/bin/python3 -c "import rclpy" 2>/dev/null; then ok "rclpy imports with /usr/bin/python3"; else bad "rclpy does not import with /usr/bin/python3"; fi
fi

section "Gazebo"
GZ=""
for f in jetty ionic harmonic garden; do
  if dpkg -s "gz-$f" >/dev/null 2>&1; then GZ=$f; break; fi
done
if [ -z "$GZ" ] && dpkg -s ignition-fortress >/dev/null 2>&1; then GZ=fortress; fi
if [ -z "$GZ" ]; then
  bad "no Gazebo release found (for Harmonic: sudo apt install gz-harmonic)"
else
  ok "Gazebo $GZ"
  if command -v gz >/dev/null 2>&1; then ok "gz command found"; else warn "gz command not on PATH"; fi
  if [ "${GZ_VERSION:-harmonic}" != "$GZ" ]; then warn "scripts export GZ_VERSION=${GZ_VERSION:-harmonic} but Gazebo $GZ is installed; set GZ_VERSION in $CFG"; fi
fi

section "Compatibility"
case "${ROS:-none}/${GZ:-none}" in
  jazzy/harmonic) ok "ROS 2 Jazzy + Gazebo Harmonic: SUPPORTED (the tested combination)" ;;
  lyrical/jetty) warn "ROS 2 Lyrical + Gazebo Jetty: EXPERIMENTAL (expected to work, not tested yet)" ;;
  humble/harmonic) warn "ROS 2 Humble + Gazebo Harmonic: EXPERIMENTAL (Humble reaches end of life in May 2027)" ;;
  *) warn "ROS 2 ${ROS:-none} + Gazebo ${GZ:-none}: UNTESTED, so expect to fix things by hand" ;;
esac

section "Python"
echo "  system python: $(/usr/bin/python3 --version 2>&1)"
for m in numpy pymavlink; do
  if /usr/bin/python3 -c "import $m" 2>/dev/null; then ok "system python has $m"; else bad "system python lacks $m  (fix: /usr/bin/python3 -m pip install --user --break-system-packages $m)"; fi
done

section "ArduPilot"
if [ -f "$AP/Tools/autotest/sim_vehicle.py" ]; then
  ok "ArduPilot at $AP ($(git -C "$AP" describe --tags --always 2>/dev/null))"
else
  bad "ArduPilot not found at $AP"
fi
if [ -x "$AP/build/sitl/bin/arducopter" ]; then ok "SITL copter is built"; else warn "SITL copter is not built yet (the first launch builds it, which takes a few minutes)"; fi
if [ -f "$VENV/bin/activate" ]; then ok "virtual environment $VENV"; else bad "virtual environment $VENV is missing"; fi
if [ -x "$VENV/bin/mavproxy.py" ]; then ok "MAVProxy is installed"; else bad "MAVProxy is missing from the virtual environment"; fi
if [ "$AP" != "$HOME/ardupilot" ]; then
  if [ -e "$HOME/ardupilot" ]; then ok "~/ardupilot exists"
  elif [ "$FIX" = 1 ]; then ln -s "$AP" "$HOME/ardupilot" && ok "created the link ~/ardupilot -> $AP"
  else warn "the scripts look for ~/ardupilot; run  doctor.sh --fix-links"; fi
fi

section "ArduPilot Gazebo plugin"
if [ -d "$PLUGIN" ]; then ok "found at $PLUGIN"; else bad "missing at $PLUGIN"; fi
if [ -f "$PLUGIN/build/libArduPilotPlugin.so" ]; then ok "plugin is built"; else bad "plugin is not built"; fi
if [ -f "$PLUGIN/worlds/iris_ardupilot.sdf" ]; then ok "world iris_ardupilot.sdf"; else bad "world iris_ardupilot.sdf is missing"; fi
if [ -d "$PLUGIN/models/iris_with_ardupilot" ]; then ok "model iris_with_ardupilot"; else bad "model iris_with_ardupilot is missing"; fi

section "Launcher scripts"
MISSING=""
for f in setup_swarm.sh start_swarm.sh gz.sh sitl_quiet.sh router.sh setup_env.sh start_env.sh swarm_node.py show_node.py start_show.sh stop_swarm.sh; do
  [ -f "$WS/scripts/$f" ] || MISSING="$MISSING $f"
done
if [ -z "$MISSING" ]; then ok "all launcher scripts are in $WS/scripts"; else bad "missing scripts:$MISSING"; fi

if [ "$IS_WSL" = 1 ]; then
  section "Windows side"
  WINHOME=$(wslpath "$(cmd.exe /c 'echo %USERPROFILE%' 2>/dev/null | tr -d '\r')" 2>/dev/null)
  if grep -qsi "networkingMode=mirrored" "$WINHOME/.wslconfig"; then ok "WSL mirrored networking is on"; else warn "WSL mirrored networking is off, so Mission Planner may not receive the drones"; fi
  if powershell.exe -NoProfile -Command "python --version" 2>&1 | grep -q "Python 3"; then ok "Python is installed on Windows"; else bad "Python is not installed on Windows (the launcher needs it)"; fi
  DESK=$(wslpath "$(powershell.exe -NoProfile -Command "[Environment]::GetFolderPath('Desktop')" | tr -d '\r')" 2>/dev/null)
  if [ -f "$DESK/SwarmLauncher.pyw" ]; then ok "launcher is on the Desktop"; else warn "SwarmLauncher.pyw is not on the Desktop"; fi
  MP1=$(powershell.exe -NoProfile -Command "Test-Path 'C:\Program Files (x86)\Mission Planner\MissionPlanner.exe'" | tr -d '\r')
  MP2=$(powershell.exe -NoProfile -Command "Test-Path 'C:\Program Files\Mission Planner\MissionPlanner.exe'" | tr -d '\r')
  if [ "$MP1" = "True" ] || [ "$MP2" = "True" ]; then ok "Mission Planner found"; else warn "Mission Planner not found in the usual places (optional)"; fi
fi

echo
echo "Summary: $OKN ok, $WARN warnings, $FAIL failures"
[ "$FAIL" -eq 0 ]
