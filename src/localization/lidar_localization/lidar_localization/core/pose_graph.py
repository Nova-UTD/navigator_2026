"""Pose graph over chunk poses, optimized with g2o (from Aaroh's offline_lidar_slam).

Vertices are chunk origins. Edges are the odometry between consecutive chunks
and the loop closures MapClosures finds. Every edge currently gets the same
information matrix and no vertex is fixed, exactly as in Aaroh's version, so
results can be compared with his. Improving that is part of the map-quality work.
"""

import g2o
import numpy as np


class PoseGraphOptimizer(g2o.SparseOptimizer):
    def __init__(self):
        super().__init__()
        solver = g2o.BlockSolverSE3(g2o.LinearSolverEigenSE3())
        super().set_algorithm(g2o.OptimizationAlgorithmLevenberg(solver))

    def add_pose(self, index: int, pose: np.ndarray, fixed: bool = False):
        vertex = g2o.VertexSE3()
        vertex.set_id(index)
        vertex.set_estimate(g2o.Isometry3d(pose))
        vertex.set_fixed(fixed)
        super().add_vertex(vertex)

    def add_relative(self, from_index: int, to_index: int, T_from_to: np.ndarray,
                     information: np.ndarray = None):
        """Constrain the pose of to_index relative to from_index."""
        edge = g2o.EdgeSE3()
        edge.set_vertex(0, self.vertex(from_index))
        edge.set_vertex(1, self.vertex(to_index))
        edge.set_measurement(g2o.Isometry3d(T_from_to))
        edge.set_information(np.identity(6) if information is None else information)
        edge.set_robust_kernel(g2o.RobustKernelHuber())
        super().add_edge(edge)

    def run(self, iterations: int):
        super().initialize_optimization()
        super().optimize(iterations)

    def pose(self, index: int) -> np.ndarray:
        return self.vertex(index).estimate().matrix()
