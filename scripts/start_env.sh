#!/bin/bash
# usage: start_env.sh N   (run setup_env.sh N first)
N=${1:?usage: start_env.sh N}
S=$HOME/swarm_ws/scripts
L=$HOME/swarm_ws/logs
mkdir -p $L $HOME/swarm_ws/control
: > $HOME/swarm_ws/control/commands
nohup $S/gz.sh > $L/gazebo.log 2>&1 < /dev/null &
sleep 20
for i in $(seq 1 $N); do
  nohup $S/sitl_quiet.sh $i > $L/sitl$i.log 2>&1 < /dev/null &
  sleep 25
done
nohup $S/router.sh $N > $L/router.log 2>&1 < /dev/null &
nohup $S/run_swarm_node.sh $N > $L/swarm_node.log 2>&1 < /dev/null &
sleep 3
nohup bash -c "source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash && ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id world" > $L/tf.log 2>&1 < /dev/null &
LIBGL_ALWAYS_SOFTWARE=1 nohup bash -c "source /opt/ros/$(ls /opt/ros | head -n 1)/setup.bash && rviz2 -d $S/swarm.rviz" > $L/rviz.log 2>&1 < /dev/null &
echo "Launched $N drones, Gazebo and RViz. Wait about a minute, then: ctl.sh takeoff"
