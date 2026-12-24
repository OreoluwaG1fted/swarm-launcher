#!/bin/bash
N=${1:?usage: run_swarm_node.sh N}
source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash
exec /usr/bin/python3 -u $HOME/swarm_ws/scripts/swarm_node.py $N
