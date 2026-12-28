import os
from pathlib import Path
import tempfile
import time
import unittest
from xml.etree import ElementTree

import launch
import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def generate_test_description():
    share = Path(get_package_share_directory("robot_motion_rviz"))
    directory = tempfile.TemporaryDirectory()
    # Exercise both base types independently of the user's installed profile.
    prefix = Path(directory.name)
    marker = prefix / "share/ament_index/resource_index/packages/robot_config"
    marker.parent.mkdir(parents=True)
    marker.touch()
    config = prefix / "share/robot_config/config/robot_config.yaml"
    config.parent.mkdir(parents=True)
    if os.getenv("PREVIEW_HANDS"):
        config.write_text("robot: {motion_backend: curobo, robot_body: unitree_g1, "
                          "end_effector: unitree_g1, base_type: floating}")
    else:
        config.write_text("robot: {motion_backend: moveit, robot_body: unitree_g1, base_type: fixed}")
    overlay = SetEnvironmentVariable("AMENT_PREFIX_PATH", str(prefix) + os.pathsep + os.environ["AMENT_PREFIX_PATH"])
    preview = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/display.launch.py")),
        launch_arguments={"rviz": "false"}.items(),
    )
    return launch.LaunchDescription([overlay, preview, launch_testing.actions.ReadyToTest()]), {"directory": directory}


class TestPreview(unittest.TestCase):
    def test_published_model(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node("check_preview", namespace="robot_preview")
        self.addCleanup(node.destroy_node)
        descriptions = []
        joints = set()
        frames = set()
        base_transforms = {}
        floating = bool(os.getenv("PREVIEW_HANDS"))
        base_topic = "tf" if floating else "tf_static"
        expected_x = 0.25 if floating else 0.0
        base_pose = node.create_publisher(Pose, "base_pose", 1)
        pose = Pose()
        pose.position.x = 0.25
        pose.orientation.w = 1.0
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "robot_description", descriptions.append, retained)
        node.create_subscription(JointState, "joint_states", lambda msg: joints.update(msg.name), 10)

        def collect_frames(msg, topic):
            for transform in msg.transforms:
                frames.add(transform.child_frame_id)
                if transform.child_frame_id == "base_link":
                    base_transforms[topic] = transform

        node.create_subscription(TFMessage, "tf_static", lambda msg: collect_frames(msg, "tf_static"), retained)
        node.create_subscription(TFMessage, "tf", lambda msg: collect_frames(msg, "tf"), 10)
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if floating:
                base_pose.publish(pose)
            rclpy.spin_once(node, timeout_sec=0.2)
            if descriptions and frames and joints:
                model = ElementTree.fromstring(descriptions[-1].data)
                base = base_transforms.get(base_topic)
                expected_frames = {link.get("name") for link in model.findall("link")} - {"world"}
                if (frames == expected_frames and base and
                        base.transform.translation.x == expected_x):
                    break
        self.assertTrue(descriptions, "Missing robot_description")
        preview = ("robot_state_publisher", "/robot_preview")
        services = node.get_service_names_and_types_by_node(*preview)
        self.assertFalse([name for name, types in services if any(t.startswith("rcl_interfaces/srv/") for t in types)])
        publishers = dict(node.get_publisher_names_and_types_by_node(*preview))
        self.assertIn("/robot_preview/robot_description", publishers)
        self.assertNotIn("/parameter_events", publishers)
        model = ElementTree.fromstring(descriptions[-1].data)
        self.assertEqual(frames, {link.get("name") for link in model.findall("link")} - {"world"})
        self.assertEqual(set(base_transforms), {base_topic})
        self.assertEqual(base_transforms[base_topic].header.frame_id, "world")
        self.assertEqual(base_transforms[base_topic].transform.translation.x, expected_x)
        if not floating:
            # A late subscriber must receive the entire static tree in one sample.
            late_static = []
            node.create_subscription(TFMessage, "tf_static", late_static.append, retained)
            deadline = time.monotonic() + 3
            while not late_static and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertTrue(late_static)
            fixed_links = {j.find("child").get("link") for j in model.findall("joint") if j.get("type") == "fixed"}
            self.assertEqual({t.child_frame_id for t in late_static[0].transforms}, fixed_links)
        self.assertEqual(joints, {j.get("name") for j in model.findall("joint") if j.get("type") != "fixed"})
        if os.getenv("PREVIEW_HANDS"):
            self.assertEqual(len(joints), 43)
            self.assertIn("right_hand_thumb_2_link", frames)
            self.assertIn("left_hand_thumb_2_link", frames)
