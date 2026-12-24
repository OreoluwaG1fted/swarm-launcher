#!/bin/bash
echo "Swarm console. Commands: takeoff | go | hold | land | formation NAME | spacing M | altitude M | goal X Y | quit"
echo "Formations: wedge line column ring grid stack"
while true; do
  read -e -p "swarm> " line || break
  [ "$line" = "quit" ] && break
  [ -n "$line" ] && echo "$line" >> ~/swarm_ws/control/commands
done
