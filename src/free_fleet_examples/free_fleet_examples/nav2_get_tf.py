#!/usr/bin/env python3

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import (
    Buffer,
    TransformListener,
    LookupException,
    ConnectivityException,
    ExtrapolationException,
)


def qualify(namespace: str, frame: str) -> str:
    if not namespace:
        return frame.lstrip("/")
    if frame.startswith("/"):
        frame = frame[1:]
    if frame.startswith(f"{namespace}/"):
        return frame
    return f"{namespace}/{frame}"


def main(argv=sys.argv):
    rclpy.init(args=argv)
    args_without_ros = rclpy.utilities.remove_ros_args(argv)

    parser = argparse.ArgumentParser()
    parser.add_argument("--namespace", "-n", default="")
    parser.add_argument("--map-frame", "-m", default="map")
    parser.add_argument("--base-footprint-frame", "-b", default="base")
    args = parser.parse_args(args_without_ros[1:])

    node = Node("nav2_get_tf_direct")
    node.set_parameters([
        Parameter("use_sim_time", Parameter.Type.BOOL, True)
    ])

    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)

    target_frame = qualify(args.namespace, args.map_frame)
    source_frame = qualify(args.namespace, args.base_footprint_frame)

    node.get_logger().info("use_sim_time=True")
    node.get_logger().info(f"Looking up TF: {target_frame} <- {source_frame}")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    rclpy.time.Time()
                )
                print(transform)
            except (LookupException, ConnectivityException, ExtrapolationException) as e:
                node.get_logger().info(
                    f"Unable to get transform between {source_frame} and {target_frame}: {e}"
                )
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)