#!/bin/bash
# single drone with lidar + SLAM (run setup_slam.sh first)
S=$HOME/swarm_ws/scripts
L=$HOME/swarm_ws/logs
mkdir -p $L $HOME/swarm_ws/control
: > $HOME/swarm_ws/control/commands
rm -f $HOME/swarm_ws/control/headless
ROS='source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash'
nohup $S/gz.sh > $L/gazebo.log 2>&1 < /dev/null &
sleep 20
nohup $S/sitl_quiet.sh 1 > $L/sitl1.log 2>&1 < /dev/null &
sleep 25
nohup $S/router.sh 1 > $L/router.log 2>&1 < /dev/null &
nohup bash -c "$ROS && ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' --ros-args -r /scan:=/scan_raw" > $L/bridge.log 2>&1 < /dev/null &
nohup bash -c "$ROS && ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id world" > $L/tf.log 2>&1 < /dev/null &
nohup bash -c "$ROS && exec /usr/bin/python3 -u $S/drone_odom.py" > $L/odom.log 2>&1 < /dev/null &
nohup bash -c "$ROS && exec /usr/bin/python3 -u $S/scan_fix.py" > $L/scanfix.log 2>&1 < /dev/null &
nohup bash -c "$ROS && exec /usr/bin/python3 -u $S/reveal.py" > $L/reveal.log 2>&1 < /dev/null &
nohup bash -c "$ROS && ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$S/slam.yaml use_sim_time:=true" > $L/slam.log 2>&1 < /dev/null &
nohup $S/run_swarm_node.sh 1 > $L/swarm_node.log 2>&1 < /dev/null &
sleep 3
LIBGL_ALWAYS_SOFTWARE=1 nohup bash -c "$ROS && rviz2 -d $S/slam.rviz --ros-args -p use_sim_time:=true" > $L/rviz.log 2>&1 < /dev/null &
echo "Launched the lidar drone with SLAM. Wait about a minute, then take off."
