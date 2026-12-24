#!/bin/bash
# usage: start_swarm_map.sh N   (run setup_swarm_map.sh N first)
N=${1:?usage: start_swarm_map.sh N}
S=$HOME/swarm_ws/scripts
L=$HOME/swarm_ws/logs
mkdir -p $L $HOME/swarm_ws/control
: > $HOME/swarm_ws/control/commands
rm -f $HOME/swarm_ws/control/headless
ROS='source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash'
nohup $S/gz.sh > $L/gazebo.log 2>&1 < /dev/null &
sleep 20
for i in $(seq 1 $N); do
  nohup $S/sitl_quiet.sh $i > $L/sitl$i.log 2>&1 < /dev/null &
  sleep 25
done
nohup $S/router.sh $N > $L/router.log 2>&1 < /dev/null &
BR="'/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'"
for i in $(seq 1 $N); do BR="$BR '/scan$i@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'"; done
nohup bash -c "$ROS && ros2 run ros_gz_bridge parameter_bridge $BR" > $L/bridge.log 2>&1 < /dev/null &
nohup bash -c "$ROS && ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id world --ros-args -r __node:=tf_map_world" > $L/tf.log 2>&1 < /dev/null &
nohup bash -c "$ROS && ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id odom --ros-args -r __node:=tf_world_odom" > $L/tf2.log 2>&1 < /dev/null &
nohup bash -c "$ROS && exec /usr/bin/python3 -u $S/swarm_odom.py $N" > $L/odom.log 2>&1 < /dev/null &
nohup bash -c "$ROS && exec /usr/bin/python3 -u $S/swarm_map.py $N" > $L/map.log 2>&1 < /dev/null &
nohup $S/run_swarm_node.sh $N > $L/swarm_node.log 2>&1 < /dev/null &
python3 $S/make_rviz.py $N $S/swarm_map.rviz
sleep 3
LIBGL_ALWAYS_SOFTWARE=1 nohup bash -c "$ROS && rviz2 -d $S/swarm_map.rviz --ros-args -p use_sim_time:=true" > $L/rviz.log 2>&1 < /dev/null &
echo "Launched $N lidar drones with a shared map. Wait about a minute, then take off."
