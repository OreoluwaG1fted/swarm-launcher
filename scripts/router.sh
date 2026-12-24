#!/bin/bash
N=${1:?usage: router.sh N}
source ~/venv-ardupilot/bin/activate
ARGS=""
for i in $(seq 1 $N); do ARGS="$ARGS --master=udpin:127.0.0.1:$((14650 + 10*(i-1)))"; done
mavproxy.py $ARGS --out=udp:127.0.0.1:14600 --daemon
