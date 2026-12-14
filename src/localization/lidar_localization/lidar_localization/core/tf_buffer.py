"""A small tf buffer for offline tools: look up transforms recorded in a bag.

The live node uses tf2_ros. build_map and evaluate read bags without ROS
running, so they need their own buffer: transforms are added as (parent, child,
stamp, T) and looked up between any two frames of the same tree, interpolated
at a given time.
"""

import bisect
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from .geometry import interpolate_pose, invert


class TransformLookupError(LookupError):
    pass


@dataclass
class _Edge:
    parent: str
    child: str
    static: bool = False
    stamps: List[float] = field(default_factory=list)
    poses: List[np.ndarray] = field(default_factory=list)  # T_parent_child
    _sorted: bool = True

    def add(self, stamp: float, T: np.ndarray):
        if self.stamps and stamp < self.stamps[-1]:
            self._sorted = False
        self.stamps.append(stamp)
        self.poses.append(T)

    def at(self, stamp: float, tolerance_s: float, nearest: bool = False) -> np.ndarray:
        if self.static:
            return self.poses[-1]
        if not self._sorted:
            order = np.argsort(self.stamps, kind='stable')
            self.stamps = [self.stamps[i] for i in order]
            self.poses = [self.poses[i] for i in order]
            self._sorted = True
        i = bisect.bisect_left(self.stamps, stamp)
        if i < len(self.stamps) and self.stamps[i] == stamp:
            return self.poses[i]
        if 0 < i < len(self.stamps):
            t0, t1 = self.stamps[i - 1], self.stamps[i]
            return interpolate_pose(self.poses[i - 1], self.poses[i], (stamp - t0) / (t1 - t0))
        # Outside the recorded range: allow a small extrapolation by holding the nearest value.
        edge = 0 if i == 0 else len(self.stamps) - 1
        if nearest or abs(self.stamps[edge] - stamp) <= tolerance_s:
            return self.poses[edge]
        raise TransformLookupError(
            f'No transform {self.parent} -> {self.child} at t={stamp:.3f}: recorded from '
            f'{self.stamps[0]:.3f} to {self.stamps[-1]:.3f}')


class TransformBuffer:
    def __init__(self, tolerance_s: float = 0.1):
        # How far outside the recorded times a lookup may still use the nearest value.
        self.tolerance_s = tolerance_s
        self._edges: Dict[str, _Edge] = {}  # child -> edge to its parent

    def add(self, parent: str, child: str, stamp: float, T: np.ndarray, static: bool = False):
        parent, child = parent.lstrip('/'), child.lstrip('/')
        edge = self._edges.get(child)
        if edge is None or edge.parent != parent:
            # A frame has one parent; a new parent replaces the old one.
            edge = _Edge(parent=parent, child=child, static=static)
            self._edges[child] = edge
        if static:
            edge.static = True
            edge.stamps, edge.poses = [stamp], [T]
        else:
            edge.add(stamp, T)

    def frames(self):
        return set(self._edges) | {e.parent for e in self._edges.values()}

    def _chain_to_root(self, frame: str) -> List[str]:
        chain = [frame]
        while chain[-1] in self._edges:
            chain.append(self._edges[chain[-1]].parent)
            if len(chain) > 100:
                raise TransformLookupError(f'tf loop around {frame}')
        return chain

    def _pose_in_ancestor(self, frame: str, ancestor: str, stamp: float, nearest: bool) -> np.ndarray:
        """T_ancestor_frame, composed along the chain from frame up to ancestor."""
        T = np.eye(4)
        current = frame
        while current != ancestor:
            edge = self._edges[current]
            T = edge.at(stamp, self.tolerance_s, nearest) @ T
            current = edge.parent
        return T

    def lookup(self, target: str, source: str, stamp: float, nearest: bool = False) -> np.ndarray:
        """T_target_source at stamp: maps points in the source frame into the target frame.

        Outside the recorded times a lookup fails, unless nearest: then it uses the closest
        recorded value. Use nearest for links that never change (a sensor's mounting), which
        a bridge may still send on /tf and start a moment after the first scan.
        """
        target, source = target.lstrip('/'), source.lstrip('/')
        if target == source:
            return np.eye(4)
        known = self.frames()
        for name in (target, source):
            if name not in known:
                raise TransformLookupError(f'Frame "{name}" is not in the recorded tf (frames: {sorted(known)})')
        source_chain = self._chain_to_root(source)
        target_chain = self._chain_to_root(target)
        common: Optional[str] = next((f for f in source_chain if f in set(target_chain)), None)
        if common is None:
            raise TransformLookupError(f'Frames "{target}" and "{source}" are not connected in tf')
        T_common_source = self._pose_in_ancestor(source, common, stamp, nearest)
        T_common_target = self._pose_in_ancestor(target, common, stamp, nearest)
        return invert(T_common_target) @ T_common_source
