# Package:   voxel_3d
# Filename:  client.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""
Use the voxel volume from another Python node, with no service round trip.

    from voxel_3d.ros.client import VoxelClient

    self.voxels = VoxelClient(self)          # in your node's __init__
    ...
    if self.voxels.volume is not None:
        camera, why = self.voxels.camera('front')
        hits = self.voxels.volume.pixel_to_3d(u, v, camera)
        seen = self.voxels.volume.visibility(points, camera)
"""
from navigator_msgs.msg import VoxelVolume
from tf2_ros import Buffer, TransformListener

from .cameras import CameraBook
from .convert import msg_to_volume

DEFAULT_CAMERAS = {n: f'/carla/hero/rgb_{n}/camera_info'
                   for n in ('front', 'right', 'back', 'left')}


class VoxelClient:
    """A local, always current copy of the voxel volume and the cameras."""

    def __init__(self, node, camera_info_topics=None, tf_buffer=None, on_volume=None):
        """
        camera_info_topics: {name: topic}, the CARLA cameras by default.

        tf_buffer: your node's buffer, if it has one already.
        on_volume: called with this client after each new volume.
        """
        self.volume = None  # voxel_3d.core.VoxelVolume, updated in place each frame
        self.header = None  # its stamp and frame
        self._on_volume = on_volume
        if tf_buffer is None:
            tf_buffer = Buffer()
            self._listener = TransformListener(tf_buffer, node)
        self._cameras = CameraBook(node, tf_buffer, 'base_link',
                                   camera_info_topics or DEFAULT_CAMERAS)
        node.create_subscription(VoxelVolume, '/perception/voxels/volume', self._store, 1)

    def _store(self, msg):
        """Decode the new volume into the same memory, then tell the owner."""
        self.volume = msg_to_volume(msg, reuse=self.volume)
        self.header = msg.header
        if self._on_volume:
            self._on_volume(self)

    def camera(self, name):
        """Return (Camera, '') or (None, why not)."""
        return self._cameras.get(name)
