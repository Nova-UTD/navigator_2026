#!/bin/bash
# Package:   voxel_3d
# Filename:  run_bag.sh
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License

# Usage: run_bag.sh <bag folder> <run name>. Plays a robot bag through voxel_3d (no CARLA).
set -u
D=~/voxel_3d_demo; mkdir -p $D/runs/$2
docker run --rm --name voxel3d_$2_$USER --network none --ipc private -e ROS_DOMAIN_ID=57 \
  -v $D/nav:/navigator -v $D/runs:/runs -v $1:/bag --entrypoint bash ghcr.io/nova-utd/navigator:dev -c "
  source /opt/ros/humble/setup.bash; source /navigator/install/setup.bash
  [ -f /bag/metadata.yaml ] || ros2 bag reindex -s sqlite3 /bag
  ros2 launch voxel_3d robot.launch.py use_sim_time:=true > /runs/$2/voxel.log 2>&1 &
  python3 /navigator/src/perception/voxel_3d/tools/demo/record_bag.py /runs/$2/frames 80 &
  recorder=\$!
  sleep 4
  ros2 bag play /bag --clock 50 -r 0.25 --topics /ouster/points /tf /tf_static /odometry \
    /zed_{front,left,right,rear}/zed_node/rgb/color/rect/{image,camera_info} > /runs/$2/play.log 2>&1
  wait \$recorder"
grep -iE 'error|warn' $D/runs/$2/voxel.log | cut -c1-200 | sort | uniq -c | sort -rn | head -5
