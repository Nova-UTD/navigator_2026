#!/bin/bash
# Package:   voxel_3d
# Filename:  run_carla.sh
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License

# Usage: run_carla.sh <seconds> <run name>. On the lab machine, with CARLA on port 2057.
# Starts the bridge, traffic, ground filter, voxel_3d and the recorder, then stops them all.
set -u
SECONDS_TO_RUN=$1; RUN=$2; D=~/voxel_3d_demo; mkdir -p $D/runs/$RUN
DEMO=/navigator/src/perception/voxel_3d/tools/demo
stop() { docker rm -f voxel3d_bridge_$USER voxel3d_nav_$USER >/dev/null 2>&1; }
trap stop EXIT; stop
COMMON="--network host --ipc host -e ROS_DOMAIN_ID=57 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
docker run -d --name voxel3d_bridge_$USER $COMMON -v /home/share/carla:/carla:ro \
  -v $D/iface:/carla_interface -v $D/nav:/navigator:ro -v $D/runs:/runs --entrypoint bash carla_bridge -c "
  source /opt/ros/foxy/setup.bash; source /carla-ros-bridge/install/setup.bash; source /carla_interface/install/setup.bash
  export PYTHONPATH=/carla/PythonAPI/carla/:/carla/PythonAPI/carla/dist/carla-0.9.13-py3.7-linux-x86_64.egg:\$PYTHONPATH
  ros2 launch $DEMO/carla_bridge.launch.py > /runs/$RUN/bridge.log 2>&1 &
  python3 $DEMO/carla_traffic.py /runs/$RUN/actors.jsonl $((SECONDS_TO_RUN + 15)) > /runs/$RUN/traffic.log 2>&1" >/dev/null
for i in $(seq 60); do grep -q '^cars' $D/runs/$RUN/traffic.log 2>/dev/null && break; sleep 1; done
cat $D/runs/$RUN/traffic.log
docker run --rm --name voxel3d_nav_$USER $COMMON -v $D/nav:/navigator -v $D/runs:/runs --entrypoint bash \
  ghcr.io/nova-utd/navigator:dev -c "source /opt/ros/humble/setup.bash; source /navigator/install/setup.bash
  ros2 launch voxel_3d voxel_3d.launch.py > /runs/$RUN/voxel.log 2>&1 &
  sleep 3; python3 $DEMO/record.py /runs/$RUN/frames $SECONDS_TO_RUN"
tail -5 $D/runs/$RUN/voxel.log
