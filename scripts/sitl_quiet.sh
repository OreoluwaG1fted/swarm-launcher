#!/bin/bash
i=${1:?usage: sitl_quiet.sh i}
cd ~/ardupilot
source ~/venv-ardupilot/bin/activate
EXTRA=""
[ "$i" != "1" ] && EXTRA="--no-rebuild"
./Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
  -I$((i-1)) --sysid $i \
  --out=udp:127.0.0.1:$((14550 + 10*(i-1))) \
  --out=udp:127.0.0.1:$((14650 + 10*(i-1))) \
  --out=udp:127.0.0.1:$((14750 + 10*(i-1))) \
  --out=udp:127.0.0.1:$((14850 + 10*(i-1))) \
  --mavproxy-args="--daemon" $EXTRA
