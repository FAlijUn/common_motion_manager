#!/usr/bin/env python3
"""Home the robot, start teleop and visualize mapped end-effector goals and measured TF."""
import argparse
from contextlib import contextmanager
from pathlib import Path
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from robot_task_msg.action import ExecuteTask
from robot_task_msg.msg import TeleopInput
from visualization_msgs.msg import Marker, MarkerArray


INPUT = '/teleop/input'
MARKERS = '/robot_analysis/teleop_markers'


def bag_samples(directory):
    import rosbag2_py
    metadata = yaml.safe_load((directory / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if topics.get(INPUT) != 'robot_task_msg/msg/TeleopInput':
        raise ValueError(f'{directory} must contain {INPUT} of type robot_task_msg/msg/TeleopInput')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[INPUT]))
    while reader.has_next():
        _, data, stamp = reader.read_next()
        yield stamp, deserialize_message(data, TeleopInput)


def cube(namespace, frame, pose, *, target):
    marker = Marker(ns=namespace, id=int(target), type=Marker.CUBE, action=Marker.ADD)
    marker.header.frame_id = frame
    marker.frame_locked = True
    marker.pose = pose
    size = 0.065 if target else 0.035
    marker.scale.x = marker.scale.y = marker.scale.z = size
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
        (1.0, 0.45, 0.0, 0.45) if target else (0.0, 0.95, 1.0, 1.0))
    marker.lifetime = Duration(seconds=0.5).to_msg()
    return marker


class Analysis(Node):
    def __init__(self):
        super().__init__('teleop_wrist_analysis')
        self.client = ActionClient(self, ExecuteTask, '/robot_task_manager/execute_task')
        self.markers = self.create_publisher(MarkerArray, MARKERS, 5)
        mapping = Path(get_package_share_directory('robot_end_position_follow')) / 'config/input_mapping.yaml'
        arms = yaml.safe_load(mapping.read_text())['input_mapping']['targets'].values()
        self.actual_by_topic = {}
        for arm in arms:
            name = arm['target']
            topic = f'/teleop/{name}/target_pose'
            self.create_subscription(PoseStamped, topic, lambda msg, n=name: self.show_goal(n, msg),
                                     qos_profile_sensor_data)
            # RViz transforms each identity pose from the measured tip TF on every frame.
            pose = Pose()
            pose.orientation.w = 1.0
            self.actual_by_topic[topic] = cube(name, arm['tip_frame'], pose, target=False)
        if not self.actual_by_topic:
            raise ValueError(f'No teleop targets configured in {mapping}')
        self.create_timer(0.1, self.show_actual)

    def active_goal_topics(self):
        # FollowSession advertises only the arms selected by the running task.
        return [topic for topic in self.actual_by_topic if self.count_publishers(topic)]

    def show_actual(self):
        actual = [self.actual_by_topic[topic] for topic in self.active_goal_topics()]
        if actual:
            self.markers.publish(MarkerArray(markers=actual))

    def show_goal(self, arm, msg):
        self.markers.publish(MarkerArray(markers=[cube(arm, msg.header.frame_id, msg.pose, target=True)]))

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    @contextmanager
    def task(self, name):
        handle = self.wait(self.client.send_goal_async(ExecuteTask.Goal(action_cmd=name)))
        if not handle.accepted:
            raise RuntimeError(f'{name} goal rejected')
        result = handle.get_result_async()
        self.get_logger().info(f'{name} accepted')
        try:
            yield result
        finally:
            if not result.done():
                self.wait(handle.cancel_goal_async())
                outcome = self.wait(result).result
                if outcome.state != 'CANCELED' and not outcome.success:
                    raise RuntimeError(f'{name} ended with {outcome.state}: {outcome.message}')

    def run(self, directory):
        if directory:
            samples = bag_samples(directory)
            first = next(samples, None)
            if first is None:
                raise ValueError('Empty teleop recording')
            replay = self.create_publisher(TeleopInput, INPUT, qos_profile_sensor_data)
        if not self.client.wait_for_server(timeout_sec=10):
            raise RuntimeError('Start sim.launch.py first: task action unavailable')
        with self.task('home') as home:
            outcome = self.wait(home).result
            if not outcome.success:
                raise RuntimeError(f'home: {outcome.message}')

        with self.task('teleop') as result:
            deadline = time.monotonic() + 4
            while True:
                if result.done():
                    outcome = result.result().result
                    raise RuntimeError(f'teleop ended during startup ({outcome.state}): {outcome.message}')
                active = self.active_goal_topics()
                input_ready = not directory or replay.get_subscription_count() > 0
                if active and input_ready:
                    self.get_logger().info('Teleop targets ready: ' + ', '.join(active))
                    break
                if time.monotonic() >= deadline:
                    missing = []
                    if not active:
                        topics = ', '.join(self.actual_by_topic)
                        missing.append(f'no analysis publisher among [{topics}]; check the running task manager '
                                       'was started with a build using -DROBOT_ENABLE_TELEOP_ANALYSIS=ON')
                    if not input_ready:
                        missing.append(f'no subscriber matched the replay publisher on {INPUT}')
                    raise RuntimeError('Teleop startup timed out: ' + '; '.join(missing))
                rclpy.spin_once(self, timeout_sec=0.02)
            if not directory:
                outcome = self.wait(result).result
                if not outcome.success:
                    raise RuntimeError(f'teleop: {outcome.message}')
                return

            start = time.monotonic()
            first_stamp = first[0]
            sample = first
            while sample:
                stamp, msg = sample
                due = start + (stamp - first_stamp) * 1e-9
                while time.monotonic() < due and not result.done():
                    rclpy.spin_once(self, timeout_sec=max(0.0, min(0.05, due - time.monotonic())))
                if result.done():
                    elapsed = (stamp - first_stamp) * 1e-9
                    raise RuntimeError(f'teleop ended at bag time {elapsed:.2f}s: {result.result().result.message}')
                msg.header.stamp = self.get_clock().now().to_msg()
                replay.publish(msg)
                rclpy.spin_once(self, timeout_sec=0)
                sample = next(samples, None)
            self.get_logger().info('Replay complete, canceling teleop')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, help='Replay /teleop/input from this bag (default: live input)')
    parser.add_argument('--existing-rviz', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Analysis()
    try:
        node.run(args.bag)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, ValueError, RuntimeError) as exc:
        sys.exit(str(exc))
