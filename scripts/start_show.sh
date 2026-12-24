#!/bin/bash
# usage: start_show.sh N   (RViz-only light show: no Gazebo, no ArduPilot)
N=${1:?usage: start_show.sh N}
S=$HOME/swarm_ws/scripts
L=$HOME/swarm_ws/logs
mkdir -p $L $HOME/swarm_ws/control $HOME/swarm_ws/shapes
: > $HOME/swarm_ws/control/show_commands
ROS='source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash'
nohup bash -c "$ROS && ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id world" > $L/tf.log 2>&1 < /dev/null &
nohup bash -c "$ROS && exec /usr/bin/python3 -u $S/show_node.py $N" > $L/show.log 2>&1 < /dev/null &
python3 $S/make_show_rviz.py $S
sleep 2
LIBGL_ALWAYS_SOFTWARE=1 nohup bash -c "$ROS && rviz2 -d $S/show_front.rviz" > $L/rviz.log 2>&1 < /dev/null &
echo "Light show started with $N drones."
