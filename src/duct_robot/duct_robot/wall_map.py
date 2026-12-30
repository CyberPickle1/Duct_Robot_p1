"""Inner walls of the duct model, used to locate the robot."""

import argparse

import numpy as np
from scipy.spatial import KDTree

from duct_robot.duct_map import OUTSIDE, DuctMap


class WallMap:
    def __init__(self, points, normals):
        """points: (N, 2) samples of the walls. normals: (N, 2), pointing into the duct."""
        self.points = points
        self.normals = normals
        self._tree = KDTree(points)

    @classmethod
    def from_mesh(cls, mesh_path, duct_map, spacing=0.02, max_slope=0.2, wall_thickness=0.06):
        """Sample the upright faces of the duct mesh that look into the duct."""
        import trimesh  # only needed offline

        mesh = trimesh.load(mesh_path)
        upright = np.flatnonzero(np.abs(mesh.face_normals[:, 2]) < max_slope)
        count = int(mesh.area_faces[upright].sum() / spacing ** 2 * 4)
        points, faces = trimesh.sample.sample_surface(
            mesh.submesh([upright], append=True, repair=False), count, seed=0)
        normals = mesh.face_normals[upright][faces][:, :2]
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        points = points[:, :2]

        # Seen from its outer face, a wall has nothing but free space in front.
        ahead = points + wall_thickness * normals
        cells = np.rint((ahead - duct_map.origin) / duct_map.resolution).astype(int)
        inside = ((cells >= 0) & (cells < duct_map.grid.shape)).all(axis=1)
        inside[inside] = duct_map.grid[tuple(cells[inside].T)] != OUTSIDE
        points, normals = points[inside], normals[inside]

        # One sample per cell and wall direction.
        keys = np.column_stack((np.rint(points / spacing), np.rint(normals * 2)))
        _, keep = np.unique(keys, axis=0, return_index=True)
        return cls(points[keep], normals[keep])

    @classmethod
    def load(cls, path):
        with np.load(path) as data:
            return cls(data['points'].astype(float), data['normals'].astype(float))

    def save(self, path):
        np.savez_compressed(path, points=self.points.astype(np.float32),
                            normals=self.normals.astype(np.float32))

    def match(self, points):
        """Signed distance to the nearest wall, positive inside the duct, and its normal."""
        _, index = self._tree.query(points)
        normals = self.normals[index]
        return np.sum((points - self.points[index]) * normals, axis=1), normals


def main():
    parser = argparse.ArgumentParser(description='Extract the inner walls from a duct mesh.')
    parser.add_argument('mesh')
    parser.add_argument('--map', required=True, help='occupancy map of the same mesh')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    walls = WallMap.from_mesh(args.mesh, DuctMap.load(args.map))
    walls.save(args.output)
    print(f'Saved {len(walls.points)} wall points to {args.output}')


if __name__ == '__main__':
    main()
