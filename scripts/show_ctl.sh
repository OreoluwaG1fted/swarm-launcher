#!/bin/bash
# usage: show_ctl.sh shape heart 50 upright 40 | color rainbow | land | ...
mkdir -p ~/swarm_ws/control
echo "$*" >> ~/swarm_ws/control/show_commands
echo "sent: $*"
