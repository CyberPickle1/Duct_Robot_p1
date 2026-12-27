"""Top-down occupancy map of the duct network, built from its 3D mesh.

Grids are indexed ``[ix, iy]``: the first axis is world X, the second world Y.
"""

from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import KDTree
from skimage.morphology import skeletonize

OUTSIDE = 0  # not part of the duct
DUCT = 1     # drivable duct
TALL = 2     # vertical section, not drivable


@dataclass
class DuctMap:
    grid: np.ndarray
    origin: np.ndarray  # world (x, y) of the centre of cell (0, 0)
    resolution: float   # metres per cell

    @classmethod
    def from_mesh(cls, mesh_path, resolution=0.025, base_height=3.0, height_tolerance=0.5):
        """Voxelise a mesh and project it onto the XY plane.

        Cells holding geometry further than ``height_tolerance`` from
        ``base_height`` are marked TALL. Slow for large meshes, so do it once
        and ``save`` the result.
        """
        import trimesh  # only needed offline

        mesh = trimesh.load(mesh_path)
        # In chunks, because voxelising a detailed mesh at once needs a lot of memory.
        chunks = np.array_split(np.arange(len(mesh.faces)), len(mesh.faces) // 20_000 + 1)
        points = np.vstack([
            mesh.submesh([faces], append=True).voxelized(resolution).points for faces in chunks])
        origin = points[:, :2].min(axis=0)
        cells = np.rint((points[:, :2] - origin) / resolution).astype(int)
        tall = np.abs(points[:, 2] - base_height) > height_tolerance

        grid = np.full(cells.max(axis=0) + 1, OUTSIDE, dtype=np.uint8)
        grid[tuple(cells.T)] = DUCT
        grid[tuple(cells[tall].T)] = TALL
        return cls(grid, origin, resolution)

    @classmethod
    def load(cls, path):
        with np.load(path) as data:
            return cls(data['grid'], data['origin'], float(data['resolution']))

    def save(self, path):
        np.savez_compressed(
            path, grid=self.grid, origin=self.origin, resolution=self.resolution)

    def to_world(self, cells):
        """Convert an (N, 2) array of cell indices to world XY in metres."""
        return self.origin + np.asarray(cells) * self.resolution

    def drivable_skeleton(self):
        """Centreline of the drivable duct, used to keep routes off the walls."""
        return skeletonize(self.grid == DUCT)


class NarrowSectionDetector:
    """Tells whether a position lies in a duct too narrow to turn around in."""

    def __init__(self, duct_map, max_width=0.45, max_distance=0.25):
        occupied = duct_map.grid != OUTSIDE
        skeleton = skeletonize(occupied)
        # Distance to the nearest wall at the centreline is half the duct width.
        half_width = distance_transform_edt(occupied)[skeleton]
        self._widths = 2.0 * half_width * duct_map.resolution
        self._centreline = KDTree(duct_map.to_world(np.argwhere(skeleton)))
        self._max_width = max_width
        self._max_distance = max_distance

    def is_narrow(self, x, y):
        distance, index = self._centreline.query((x, y))
        return bool(distance < self._max_distance and self._widths[index] < self._max_width)
