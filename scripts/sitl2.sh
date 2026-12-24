#!/bin/bash
cd ~/ardupilot
source ~/venv-ardupilot/bin/activate
./Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I1 --sysid 2 --out=udp:127.0.0.1:14560 --no-rebuild --console
