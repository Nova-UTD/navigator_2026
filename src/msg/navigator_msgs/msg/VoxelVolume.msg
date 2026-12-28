# Package:   navigator_msgs
# Filename:  VoxelVolume.msg
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License

# The 3D voxel volume around the car for one LiDAR frame, from voxel_3d.
# In Python don't decode this by hand: use voxel_3d.ros.client.VoxelClient.

std_msgs/Header header             # the LiDAR frame's stamp; frame is base_link

float32 resolution                 # m, edge of a voxel
geometry_msgs/Point origin         # low corner of voxel (0, 0, 0)
uint32 nx                          # voxels forward (x)
uint32 ny                          # voxels left (y)
uint32 nz                          # voxels up (z)

# One bit per voxel, lowest bit first. Voxel number = (ix * ny + iy) * nz + iz.
# A voxel in none of the lists is unknown: nothing has measured it.
uint8[] occupied                   # hit by the LiDAR
uint8[] free                       # a LiDAR ray passed through
uint8[] inferred                   # small gap between two hits: rays stop here too

# Which part of each occupied voxel is filled: low x y z, high x y z, in 1/255 of a voxel.
# 6 per occupied voxel, in voxel number order. Empty = treat voxels as full.
uint8[] occupied_boxes

# One per grid column, number = ix * ny + iy
float32[] ground                   # m, ground height
uint8[] ground_measured            # one bit each: 1 = the LiDAR saw the ground, 0 = filled in
