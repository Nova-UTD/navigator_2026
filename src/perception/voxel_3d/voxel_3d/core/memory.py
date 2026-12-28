# Package:   voxel_3d
# Filename:  memory.py
# Author:    Siddarth Nandyala
# Email:     siddarth.nandyala@utdallas.edu
# Copyright: 2026, Nova UTD
# License:   MIT License
"""Remembers obstacles for a few seconds after the LiDAR stops seeing them."""
import numpy as np

_BITS = 21
_HALF = 1 << (_BITS - 1)


def _dilate(mask):
    """Grow a 3D mask by one voxel in every direction."""
    for axis in range(3):
        m = np.moveaxis(mask, axis, 0)
        grown = m.copy()
        grown[1:] |= m[:-1]
        grown[:-1] |= m[1:]
        mask = np.moveaxis(grown, 0, axis)
    return mask


class VoxelMemory:
    """
    Occupied voxels, stored as a sparse list fixed to the world.

    The cost follows the number of remembered voxels, not the size of the area. Moving things
    are the tracker's job: here they're erased once rays pass through where they were.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.clear()

    def clear(self):
        """Forget everything. Call it if the pose jumps."""
        self._keys = np.empty(0, np.int64)
        self._xyz = np.empty((0, 3))
        self._seen = np.empty(0)
        self._misses = np.empty(0, np.int32)
        self._now = None

    def __len__(self):
        return len(self._keys)

    def _key(self, xyz):
        """World position -> one int64 per voxel (21 bits per axis), to compare them fast."""
        i = np.floor(xyz / self.cfg.resolution).astype(np.int64) + _HALF
        return (i[:, 0] << (2 * _BITS)) | (i[:, 1] << _BITS) | i[:, 2]

    def update(self, volume, world_from_base, now):
        """Add the live volume. world_from_base: 4x4 pose of the car at the LiDAR stamp."""
        if not self.cfg.memory_enabled:
            return
        if self._now is not None and now < self._now:
            self.clear()  # the simulator or a replay restarted
        self._now = now
        pose = np.asarray(world_from_base, np.float64).reshape(4, 4)
        rot, trans = pose[:3, :3], pose[:3, 3]

        keep = now - self._seen <= self.cfg.memory_s
        if keep.any():
            state = volume._state
            idx, inside = volume.voxel_index((self._xyz - trans) @ rot)
            seen_free = np.zeros(len(keep), bool)
            i = idx[inside]
            seen_free[inside] = state[i[:, 0], i[:, 1], i[:, 2]] == volume.FREE
            # The grids don't line up exactly, so an obstacle that is still there can land one
            # voxel over. Only count a miss if nothing next to it is occupied either.
            cand = np.flatnonzero(seen_free)
            if len(cand):
                near = np.zeros(len(cand), bool)
                shape = np.array(state.shape)
                for off in np.ndindex(3, 3, 3):
                    j = np.clip(idx[cand] + np.array(off) - 1, 0, shape - 1)
                    near |= state[j[:, 0], j[:, 1], j[:, 2]] == volume.OCCUPIED
                self._misses[cand[~near]] += 1
            keep &= self._misses < self.cfg.clear_after_misses

        live = volume.thinned_cloud().astype(np.float64) @ rot.T + trans
        # Newest first: np.unique keeps the first of each key, so a hit resets age and misses.
        keys = np.concatenate([self._key(live), self._keys[keep]])
        xyz = np.concatenate([live, self._xyz[keep]])
        seen = np.concatenate([np.full(len(live), float(now)), self._seen[keep]])
        misses = np.concatenate([np.zeros(len(live), np.int32), self._misses[keep]])
        self._keys, first = np.unique(keys, return_index=True)
        self._xyz, self._seen, self._misses = xyz[first], seen[first], misses[first]

    def remembered(self, world_from_base, now):
        """(points, age): what's remembered but not seen this frame, in base_link."""
        pose = np.asarray(world_from_base, np.float64).reshape(4, 4)
        age = now - self._seen
        m = (age > 1e-9) & (age <= self.cfg.memory_s)
        pts = (self._xyz[m] - pose[:3, 3]) @ pose[:3, :3]
        return pts.astype(np.float32), age[m]
