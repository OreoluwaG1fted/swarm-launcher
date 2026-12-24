#!/bin/bash
# usage: [FORM=v|line|column] [SPACING=5] start_swarm.sh N
N=${1:?usage: start_swarm.sh N}
S=$HOME/swarm_ws/scripts
L=$HOME/swarm_ws/logs
mkdir -p $L
nohup $S/gz.sh > $L/gazebo.log 2>&1 < /dev/null &
sleep 20
for i in $(seq 1 $N); do
  nohup $S/sitl_quiet.sh $i > $L/sitl$i.log 2>&1 < /dev/null &
  sleep 25
done
nohup $S/router.sh $N > $L/router.log 2>&1 < /dev/null &
source ~/venv-ardupilot/bin/activate
nohup python3 $S/follow.py $N ${FORM:-v} ${SPACING:-5} > $L/follow.log 2>&1 < /dev/null &
echo "Launched $N drones in the background. Logs: $L"
echo "Wait about a minute, then connect Mission Planner to UDP 14600."
