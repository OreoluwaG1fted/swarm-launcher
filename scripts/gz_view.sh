#!/bin/bash
[ -f "$HOME/.config/swarm-launcher/config.env" ] && . "$HOME/.config/swarm-launcher/config.env"
export GZ_VERSION=${GZ_VERSION:-harmonic}
gz sim -g
