#!/bin/bash
N=${1:?usage: start_swarm.sh N}
S=$HOME/swarm_ws/scripts
xterm -T "Gazebo" -hold -e $S/gz.sh &
sleep 20
for i in $(seq 1 $N); do
  xterm -T "SITL drone $i" -hold -e $S/sitl.sh $i &
  sleep 25
done
xterm -T "Router" -hold -e $S/router.sh $N &
echo "All $N SITLs and the router launched. Wait about 1 minute."
