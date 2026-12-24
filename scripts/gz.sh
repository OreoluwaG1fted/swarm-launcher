#!/bin/bash
# Gazebo with its window; server-only if ~/swarm_ws/control/headless exists
cd ~/swarm_ws/src/ardupilot_gazebo
[ -f "$HOME/.config/swarm-launcher/config.env" ] && . "$HOME/.config/swarm-launcher/config.env"
export GZ_VERSION=${GZ_VERSION:-harmonic}
export GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build:$GZ_SIM_SYSTEM_PLUGIN_PATH
export GZ_SIM_RESOURCE_PATH=$PWD/models:$PWD/worlds:$GZ_SIM_RESOURCE_PATH
if [ -f ~/swarm_ws/control/headless ]; then
  gz sim -s -r -v2 worlds/iris_swarm.sdf
else
  gz sim -r -v2 worlds/iris_swarm.sdf
fi
