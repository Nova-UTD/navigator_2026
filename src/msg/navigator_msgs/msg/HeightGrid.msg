# Package:   navigator_msgs
# Filename:  HeightGrid.msg
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License

# Top-down grid that keeps height, from voxel_3d. All arrays use nav_msgs/OccupancyGrid order:
# index = row (y, left) * info.width + column (x, forward).

std_msgs/Header header
nav_msgs/MapMetaData info

int8[] occupancy                   # 0 free, 100 occupied, -1 unknown
float32[] ground                   # m, ground height in base_link

# Heights in m above the ground in that cell. NaN if there is none.
float32[] bottom                   # lowest part of the obstacle
float32[] top                      # highest part of the obstacle
float32[] overhead                 # lowest thing the car can drive under

uint8 NONE=0
uint8 SEEN=1                       # seen in this frame
uint8 REMEMBERED=2                 # not seen in this frame
uint8[] source
