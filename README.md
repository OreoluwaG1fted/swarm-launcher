
## Install

On Windows 11 with WSL2 and Ubuntu 24.04:

The installer sets up ROS 2 Jazzy, Gazebo Harmonic, ArduPilot SITL, the ArduPilot Gazebo plugin and the launcher.
It is long (an hour or more) and needs about 20 GB. Options: `--no-ardupilot`, `--no-lidar`, `--no-windows`, `--sync-only`.
Other Ubuntu versions are not supported by the installer yet.

Afterwards run `~/swarm_ws/scripts/doctor.sh`, or press Check setup in the launcher, to see what is installed.

## Versions

| Combination | Status |
|---|---|
| Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic | Supported (tested) |
| Ubuntu 26.04, ROS 2 Lyrical, Gazebo Jetty | Experimental |
| Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic | Experimental |
| Anything else, Gazebo Classic, ROS 1 | Not supported |

Settings and version pins live in `~/.config/swarm-launcher/config.env`.
