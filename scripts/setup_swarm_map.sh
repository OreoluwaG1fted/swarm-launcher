#!/bin/bash
# usage: setup_swarm_map.sh N [forest|city|mixed] [seed]
N=${1:?usage: setup_swarm_map.sh N [style] [seed]}
STYLE=${2:-forest}
SEED=${3:-7}
S=$HOME/swarm_ws/scripts
$S/setup_env.sh $N $STYLE $SEED
python3 $S/add_lidar_swarm.py $HOME/swarm_ws/src/ardupilot_gazebo $N
[ "$N" -gt 4 ] && echo "NOTE: $N lidars is heavy under WSL, expect a low real-time factor"
echo "Swarm mapping environment ready: $N lidar drones"
