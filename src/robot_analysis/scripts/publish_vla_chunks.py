#!/usr/bin/env python3
"""Simulate VLA inference and publish one complete H01 window after each prediction."""
import argparse
from copy import deepcopy
import gzip
import json
import math
from pathlib import Path
import sys


TOPIC = '/cartesian_follow/chunk'
RECORDING = 'h01_vla_20261204_155906_276074_v2.json.gz'
NS = 1_000_000_000


def default_path():
    source = Path(__file__).resolve().parents[1] / 'data' / RECORDING
    if source.exists():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('robot_analysis')) / 'data' / RECORDING


def load_recording(path, fixed_ns=None):
    with gzip.open(path, 'rt', encoding='utf-8') as stream:
        data = json.load(stream)
    previous_seq = previous_start = -1
    if not data['frame_id'] or not data['chunks']:
        raise ValueError('Empty reference frame or recording')
    names, tips = data['target_names'], data['tip_frames']
    count = len(names)
    if not count or len(set(names)) != count or len(tips) != count or not all(names) or not all(tips):
        raise ValueError('Expected unique target names and one tip frame per target')
    for window in data['chunks']:
        start = window['start_offset_ns']
        if fixed_ns is not None:
            window['inference_ns'] = fixed_ns
        if not isinstance(window.get('inference_ns'), int) or window['inference_ns'] < 0:
            raise ValueError('Missing or invalid inference_ns. Supply --inference-ms to use a fixed duration.')
        if start <= previous_start or window['sequence'] <= previous_seq:
            raise ValueError('Invalid chunk order or timing')
        offsets = [p['time_from_start']['sec'] * NS + p['time_from_start']['nanosec']
                   for p in window['points']]
        if not offsets or offsets[0] != 0 or any(a >= b for a, b in zip(offsets, offsets[1:])):
            raise ValueError('Expected strictly increasing point offsets starting at zero')
        for point in window['points']:
            if len(point['poses']) != count or len(point['gripper_openings']) not in (0, count):
                raise ValueError('Expected one pose per target and either all or no gripper openings')
        previous_seq, previous_start = window['sequence'], start
    return data


def expires_at(window):
    last = window['points'][-1]['time_from_start']
    return window['start_offset_ns'] + last['sec'] * NS + last['nanosec']


def predictions(chunks, wait_until, prepare):
    """Run one inference at a time. Deadlines are offsets from a common ROS epoch.

    wait_until returns the actual wake-up offset, or None on shutdown. Preparing
    the recorded result counts toward inference time; subsequent requests stay
    anchored to the action timeline even if a previous request ran late.
    """
    for window in chunks:
        started = wait_until(window['start_offset_ns'])
        if started is None:
            return
        result = prepare(window, started)
        finished = wait_until(started + window['inference_ns'])
        if finished is None:
            return
        yield window, result, started, finished


def preview(data):
    elapsed = 0

    def advance(deadline):
        nonlocal elapsed
        elapsed = max(elapsed, deadline)
        return elapsed

    print('sequence  start_s  inference_ms  publish_s  points')
    for window, _, started, finished in predictions(data['chunks'], advance, lambda *_: None):
        publish = 'expired' if finished >= expires_at(window) else f'{finished/NS:.3f}'
        print(f"{window['sequence']:8d}  {started/NS:7.3f}  {(finished-started)/1e6:12.3f}  "
              f"{publish:>9}  {len(window['points']):6d}")


def run(node, data, wait_for_subscriber):
    import rclpy
    from rclpy.time import Time
    from robot_task_msg.msg import CartesianChunk
    from rosidl_runtime_py.set_message import set_message_fields

    publisher = node.create_publisher(CartesianChunk, TOPIC, 1)
    clock = node.get_clock()
    logger = node.get_logger()
    logger.info(f"{publisher.topic_name}: {len(data['chunks'])} windows")
    if wait_for_subscriber:
        logger.info('Waiting for a subscriber')
    while rclpy.ok() and (clock.now().nanoseconds == 0 or
                           (wait_for_subscriber and not publisher.get_subscription_count())):
        rclpy.spin_once(node, timeout_sec=0.05)

    def prepare(window, started):
        logger.info(f"chunk={window['sequence']} inference started at {started/NS:.3f}s")
        msg = CartesianChunk(sequence=window['sequence'], target_names=data['target_names'],
                             tip_frames=data['tip_frames'])
        msg.header.frame_id = data['frame_id']
        # Humble converts nested lists to ROS objects in place. Keep timing data intact.
        set_message_fields(msg, {'points': deepcopy(window['points'])})
        return msg

    epoch = clock.now().nanoseconds

    def wait_until(offset):
        while rclpy.ok():
            elapsed = clock.now().nanoseconds - epoch
            if elapsed >= offset:
                return elapsed
            rclpy.spin_once(node, timeout_sec=min((offset-elapsed) / NS, 0.05))
        return None

    for window, msg, started, finished in predictions(data['chunks'], wait_until, prepare):
        start = epoch + window['start_offset_ns']
        msg.header.stamp = Time(nanoseconds=start).to_msg()
        now = clock.now()
        if now.nanoseconds >= epoch + expires_at(window):
            logger.warning(f'Skipping expired chunk {msg.sequence}')
            continue
        publisher.publish(msg)
        logger.info(f'chunk={msg.sequence} published points={len(msg.points)} '
                    f'inference_ms={(finished-started)/1e6:.2f} age_ms={(now.nanoseconds-start)/1e6:.2f}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, help='Converted recording (.json.gz)')
    parser.add_argument('--wait-for-subscriber', action='store_true', help='Wait for discovery before starting')
    parser.add_argument('--dry-run', action='store_true', help='Print the relative schedule without ROS or waiting')
    parser.add_argument('--inference-ms', type=float, help='Use a fixed inference time instead of per-chunk measurements')
    args, ros_args = parser.parse_known_args()
    if ros_args and ros_args[0] != '--ros-args':
        parser.error('Unknown arguments: ' + ' '.join(ros_args))
    if args.inference_ms is not None and (not math.isfinite(args.inference_ms) or args.inference_ms < 0):
        parser.error('--inference-ms must be finite and nonnegative')
    fixed_ns = None if args.inference_ms is None else round(args.inference_ms * 1e6)
    data = load_recording(args.data or default_path(), fixed_ns)
    if args.dry_run:
        preview(data)
        return

    import rclpy
    rclpy.init(args=[sys.argv[0], *ros_args])
    node = rclpy.create_node('vla_chunk_simulator')
    try:
        run(node, data, args.wait_for_subscriber)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, KeyError, ValueError) as exc:
        sys.exit(str(exc))
