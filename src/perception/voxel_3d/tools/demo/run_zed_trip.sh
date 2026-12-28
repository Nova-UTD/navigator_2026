#!/bin/bash
# Package:   voxel_3d
# Filename:  run_zed_trip.sh
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License

# Usage: run_zed_trip.sh <bag folder> <run name>. Plays a ZED-cloud bag at 3x through voxel_3d.
set -u
D=~/voxel_3d_demo; mkdir -p $D/runs/$2
docker run --rm --name voxel3d_$2_$USER --network none --ipc private -e ROS_DOMAIN_ID=57 \
  -v $D/nav:/navigator -v $D/runs:/runs -v $1:/bag:ro --entrypoint bash ghcr.io/nova-utd/navigator:dev -c "
  source /opt/ros/humble/setup.bash; source /navigator/install/setup.bash
  sed '0,/ros__parameters:/s//ros__parameters:\n    memory_enabled: false/' \
    /navigator/src/perception/voxel_3d/config/robot.yaml > /tmp/p.yaml
  ros2 launch voxel_3d voxel_3d.launch.py use_sim_time:=false params_file:=/tmp/p.yaml > /runs/$2/voxel.log 2>&1 &
  python3 /navigator/src/perception/voxel_3d/tools/demo/record_zed_trip.py /runs/$2/frames 110 &
  recorder=\$!
  sleep 4
  ros2 bag play /bag -r 3 --topics /lidar_perception/hub/status /lidar_perception/hub/clouds/{front,left,right,rear} \
    /zed_{front,left,right,rear}/zed_node/rgb/color/rect/camera_info > /runs/$2/play.log 2>&1
  wait \$recorder"
grep -iE 'error|warn' $D/runs/$2/{voxel,play}.log | cut -c1-220 | sort | uniq -c | sort -rn | head -5
