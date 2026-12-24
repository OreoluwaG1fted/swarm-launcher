#!/bin/bash
N=${1:?usage: setup_swarm.sh N}
cd ~/swarm_ws/src/ardupilot_gazebo
W=worlds/iris_swarm.sdf
cp worlds/iris_ardupilot.sdf $W
for i in $(seq 2 $N); do
  M=models/iris_with_ardupilot_$i
  PORT=$((9002 + 10*(i-1)))
  Y=$((2*(i-1)))
  rm -rf $M
  cp -r models/iris_with_ardupilot $M
  sed -i "s#<model name=\"iris_with_ardupilot\">#<model name=\"iris_with_ardupilot_$i\">#" $M/model.sdf
  sed -i "s#<fdm_port_in>9002</fdm_port_in>#<fdm_port_in>$PORT</fdm_port_in>#" $M/model.sdf
  sed -i "s#<name>iris_with_ardupilot</name>#<name>iris_with_ardupilot_$i</name>#" $M/model.config
  sed -i "s#</world>#  <include>\n    <uri>model://iris_with_ardupilot_$i</uri>\n    <name>iris$i</name>\n    <pose>0 $Y 0.195 0 0 0</pose>\n  </include>\n</world>#" $W
done
echo "World built for $N drones:"; grep -n "<name>iris" $W
grep -rn "fdm_port_in" models/iris_with_ardupilot*/model.sdf
sed -i "s#<camera_pose>[^<]*</camera_pose>#<camera_pose>-14 $((N-1)) 5 0 0.15 0</camera_pose>#" $W
