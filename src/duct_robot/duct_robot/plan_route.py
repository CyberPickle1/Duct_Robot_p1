"""Offline tool: turn a duct mesh and a mission file into a map and a route."""

import argparse
from pathlib import Path

import yaml

from duct_robot.duct_map import DuctMap
from duct_robot.route_file import save_route
from duct_robot.route_planner import MultiFloorAStar, order_targets, plan_route


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mission', type=Path, help='YAML file with start and target cells')
    parser.add_argument('--map', type=Path, required=True, help='map file (.npz)')
    parser.add_argument('--mesh', type=Path, help='duct mesh; if given, the map is rebuilt')
    parser.add_argument('--route', type=Path, required=True, help='route file to write (.npz)')
    options = parser.parse_args(args)

    mission = yaml.safe_load(options.mission.read_text())
    if options.mesh:
        print(f'Voxelising {options.mesh} (this can take a minute)...')
        duct_map = DuctMap.from_mesh(options.mesh)
        duct_map.save(options.map)
    else:
        duct_map = DuctMap.load(options.map)

    targets = [tuple(target) for target in mission['targets']]
    planner = MultiFloorAStar([duct_map.grid], skeletons=[duct_map.drivable_skeleton()])
    route, unreachable = plan_route(planner, (0, *mission['start']), {0: targets})
    if unreachable:
        raise SystemExit(f'Unreachable targets: {[node[1:] for node in unreachable]}')

    cells = [node[1:] for node in route]
    save_route(options.route, cells, order_targets(cells, targets))
    print(f'Saved a {(len(cells) - 1) * duct_map.resolution:.0f} m route '
          f'through {len(targets)} targets to {options.route}')


if __name__ == '__main__':
    main()
