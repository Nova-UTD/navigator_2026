"""Build a prebuilt LiDAR map from a recorded drive.

    ros2 run lidar_localization build_map <bag> <map_dir> --mode slam
    ros2 run lidar_localization build_map <bag> <map_dir> --mode ground_truth --town Town02

slam works on any bag (CARLA or the real car). ground_truth needs CARLA's true
pose in the bag's tf (map -> hero), so record /tf and /tf_static.
"""

import argparse
import datetime
import os
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from ..core.config import load_config, read_params_file
from ..core.map_builder import MODES, Scan, build_map
from ..core.map_db import FORMAT_VERSION, map_settings, save_map
from . import bag_io


def default_params_file(name: str = 'params.carla.yaml') -> str:
    try:
        return os.path.join(get_package_share_directory('lidar_localization'), 'config', name)
    except PackageNotFoundError:
        return os.path.join(os.path.dirname(__file__), '..', '..', 'config', name)


def add_common_args(parser: argparse.ArgumentParser):
    parser.add_argument('--params', default=default_params_file(),
                        help='params file with the localization settings (default: the package\'s params.carla.yaml)')
    parser.add_argument('--lidar-topic', help='LiDAR topic (default: input_topic from the params file)')
    parser.add_argument('--vehicle-frame', help='the car\'s frame (default: vehicle_frame from the params file)')
    parser.add_argument('--map-frame', help='map frame (default: map_frame from the params file)')
    parser.add_argument('--truth-frame', default='hero',
                        help='frame of the car\'s TRUE pose in the bag\'s tf (CARLA: hero). Empty for none.')


def resolve(args) -> dict:
    params = read_params_file(args.params)
    return {
        'lidar_topic': args.lidar_topic or params['input_topic'],
        'vehicle_frame': args.vehicle_frame or params['vehicle_frame'],
        'map_frame': args.map_frame or params['map_frame'],
        'truth_frame': args.truth_frame,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag', help='recorded drive (a ROS 2 bag directory)')
    parser.add_argument('map_dir', help='where to write the map (created if missing)')
    parser.add_argument('--mode', choices=MODES, required=True,
                        help='slam: positions from KISS-ICP + loop closure. ground_truth: CARLA\'s true pose.')
    parser.add_argument('--town', default='', help='town the bag was recorded in, e.g. Town02 (checked when loading)')
    add_common_args(parser)
    args = parser.parse_args(argv)

    config = load_config(args.params)
    names = resolve(args)
    if args.mode == 'ground_truth' and not names['truth_frame']:
        parser.error('--mode ground_truth needs --truth-frame')

    total = bag_io.message_count(args.bag, names['lidar_topic'])
    print(f'Reading tf from {args.bag} ...')
    tf = bag_io.read_tf(args.bag)
    print(f'Building a {args.mode} map from {total} scans on {names["lidar_topic"]} ...')

    def progress(i):
        if i % 100 == 0:
            print(f'  scan {i}/{total}', flush=True)

    scans = (Scan(stamp=s.stamp, points=s.points, truth_pose=s.truth_pose)
             for s in bag_io.iter_scans(args.bag, names['lidar_topic'], names['vehicle_frame'], config, tf,
                                        names['map_frame'], names['truth_frame']))
    result = build_map(scans, args.mode, config, progress,
                       max_threads=int(read_params_file(args.params).get('max_threads', 0)))
    if not result.points:
        print(f'No local maps: the drive is shorter than local_map_range_m ({config.local_map_range_m} m)'
              + (f', or {result.scans_skipped} scans had no true pose' if result.scans_skipped else ''),
              file=sys.stderr)
        return 1

    metadata = {
        'format_version': FORMAT_VERSION,
        'mode': args.mode,
        'source_bag': os.path.abspath(args.bag),
        'lidar_topic': names['lidar_topic'],
        'town': args.town,
        'frame_id': names['map_frame'] if args.mode == 'ground_truth' else 'slam (origin at the first scan)',
        'created': datetime.datetime.now().isoformat(timespec='seconds'),
        'settings': map_settings(config),
        'scans_used': result.scans_used,
        'scans_skipped': result.scans_skipped,
        'loop_closures': result.loop_closures,
    }
    if result.truth_alignment is not None:
        # Places this map in the true map frame. Only the evaluate tool uses it.
        metadata['truth_alignment'] = [float(v) for v in result.truth_alignment.reshape(16)]
    save_map(args.map_dir, result.points, result.poses, metadata, raw_poses=result.raw_poses,
             truth_poses=result.truth_poses)
    print(f'Wrote {len(result.points)} local maps to {args.map_dir} '
          f'({result.scans_used} scans used, {result.scans_skipped} skipped, {result.loop_closures} loop closures)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
