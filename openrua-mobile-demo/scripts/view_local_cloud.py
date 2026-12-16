#!/usr/bin/env python3
"""Publish an OpenRUA binary RGB PLY as a static ROS 2 PointCloud2."""

import argparse
import math
import struct
from pathlib import Path


def load_cloud(path: Path, stride: int):
    with path.open("rb") as stream:
        header = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PLY header is incomplete")
            value = line.decode("ascii").strip()
            header.append(value)
            if value == "end_header":
                break
        if "format binary_little_endian 1.0" not in header:
            raise ValueError("Expected a binary little-endian PLY")
        vertex = next((line for line in header if line.startswith("element vertex ")), None)
        if vertex is None:
            raise ValueError("PLY has no vertex count")
        count = int(vertex.split()[-1])
        expected = [
            "property float x", "property float y", "property float z",
            "property uchar red", "property uchar green", "property uchar blue",
        ]
        if [line for line in header if line.startswith("property ")] != expected:
            raise ValueError("Unexpected PLY vertex fields")
        data = stream.read()
    record = struct.Struct("<fffBBB")
    if len(data) != count * record.size:
        raise ValueError(f"Expected {count * record.size} data bytes, found {len(data)}")
    output = bytearray()
    kept = 0
    for index, (x, y, z, red, green, blue) in enumerate(record.iter_unpack(data)):
        if index % stride or not all(map(math.isfinite, (x, y, z))):
            continue
        output.extend(struct.pack("<fffI", x, y, z, red << 16 | green << 8 | blue))
        kept += 1
    return count, kept, bytes(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ply", type=Path)
    parser.add_argument("--stride", type=int, default=4)
    parser.add_argument("--topic", default="/openrua/local_cloud")
    parser.add_argument("--check", action="store_true", help="validate PLY without starting ROS")
    args = parser.parse_args()
    if args.stride < 1:
        parser.error("--stride must be at least 1")
    total, count, cloud = load_cloud(args.ply, args.stride)
    print(f"PLY: {total:,} points; publishing {count:,} points", flush=True)
    if args.check:
        return

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField

    rclpy.init()
    node = Node("openrua_local_cloud_viewer")
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    publisher = node.create_publisher(PointCloud2, args.topic, qos)
    message = PointCloud2()
    message.header.frame_id = "world"
    message.height = 1
    message.width = count
    message.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    message.is_bigendian = False
    message.point_step = 16
    message.row_step = 16 * count
    message.data = cloud
    message.is_dense = True

    def publish():
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)

    publish()
    node.create_timer(1.0, publish)
    print(f"RViz topic: {args.topic}; fixed frame: world", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
