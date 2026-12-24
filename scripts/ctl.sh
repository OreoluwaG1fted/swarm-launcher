#!/bin/bash
# usage: ctl.sh takeoff | go | hold | land | formation NAME | spacing M | altitude M | goal X Y
mkdir -p ~/swarm_ws/control
echo "$*" >> ~/swarm_ws/control/commands
echo "sent: $*"
