#!/usr/bin/env python3
"""Register the H01 table in the running collision scene."""
import argparse
import sys

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from robot_task_msg.srv import AddCollisionObject
from shape_msgs.msg import SolidPrimitive


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Node('add_table')
    try:
        service = '/robot_collision_manager/add_collision_object'
        client = node.create_client(AddCollisionObject, service)
        if not client.wait_for_service(timeout_sec=15):
            node.get_logger().error(f'Service unavailable: {service}')
            return 1

        table = AddCollisionObject.Request(id='table')
        table.primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.8, 1.2, 0.05])
        # Above the right gripper at home, in the H01 world frame.
        table.pose.position.x = 0.9
        table.pose.position.y = 0.0
        table.pose.position.z = 1.1
        table.pose.orientation.w = 1.0
        future = client.call_async(table)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done():
            node.get_logger().error('Timed out waiting for AddCollisionObject response')
            return 1
        response = future.result()
        if not response.success:
            node.get_logger().error(response.message)
            return 1
        p = table.pose.position
        node.get_logger().info(f'Added table at ({p.x}, {p.y}, {p.z}) in Link_World')
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
