#!/bin/bash
# usage: setup_env.sh N [forest|city|mixed] [seed]
N=${1:?usage: setup_env.sh N [style] [seed]}
STYLE=${2:-forest}
SEED=${3:-7}
S=$HOME/swarm_ws/scripts
$S/setup_swarm.sh $N > /dev/null
python3 $S/make_scenario.py $STYLE $SEED $HOME/swarm_ws/scenarios/current.json
python3 $S/gen_world.py $HOME/swarm_ws/src/ardupilot_gazebo/worlds/iris_swarm.sdf $HOME/swarm_ws/scenarios/current.json
echo "Environment ready: $STYLE, $N drones"
sed -i 's#<cast_shadows>1</cast_shadows>#<cast_shadows>0</cast_shadows>#; s#<cast_shadows>true</cast_shadows>#<cast_shadows>false</cast_shadows>#' $HOME/swarm_ws/src/ardupilot_gazebo/worlds/iris_swarm.sdf
