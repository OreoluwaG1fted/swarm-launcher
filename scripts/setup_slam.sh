#!/bin/bash
# usage: setup_slam.sh [forest|city|mixed] [seed]
STYLE=${1:-forest}
SEED=${2:-7}
S=$HOME/swarm_ws/scripts
$S/setup_env.sh 1 $STYLE $SEED
python3 $S/add_lidar.py $HOME/swarm_ws/src/ardupilot_gazebo
echo "SLAM environment ready: $STYLE course, 1 lidar drone"
