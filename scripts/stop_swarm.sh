#!/bin/bash
pkill -f follow.py; pkill -f swarm_node.py; pkill rviz2; pkill -f show_node.py; pkill -f drone_odom.py; pkill -f swarm_odom.py; pkill -f swarm_map.py; pkill -f reveal.py; pkill -f scan_fix.py; pkill -f parameter_bridge; pkill -f slam_toolbox; pkill -f static_transform_publisher; pkill -f arducopter; pkill -f mavproxy; pkill -f sim_vehicle; pkill -f "gz sim"; pkill xterm
echo stopped
