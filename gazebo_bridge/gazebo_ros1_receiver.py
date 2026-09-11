#!/usr/bin/env python3
"""Receive project Gazebo sensor frames and publish ROS 1 FAST-LIO inputs.

This receiver intentionally binds only an IPv4 loopback socket. Its matching
host-side exporter owns the Gazebo Harmonic Transport 13 dependency; this node
therefore stays compatible with the existing ROS Noetic container.
"""
import argparse
import math
import socket
import struct

import rospy
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, PointField


MAGIC = b"FLIO"
VERSION = 1
CLOCK, IMU, LIDAR, GROUND_TRUTH = 1, 2, 3, 4
HEADER = struct.Struct("!4sBBHI")
MAX_PAYLOAD = 16 * 1024 * 1024
MAX_POINTS = 2 * 1024 * 1024


class Reader:
    """Bounds-checked reader for the documented exporter binary protocol."""

    def __init__(self, payload):
        self.payload = memoryview(payload)
        self.offset = 0

    def take(self, size):
        if size < 0 or self.offset + size > len(self.payload):
            raise ValueError("truncated bridge payload")
        result = self.payload[self.offset:self.offset + size]
        self.offset += size
        return result

    def u16(self):
        return struct.unpack("!H", self.take(2))[0]

    def u32(self):
        return struct.unpack("!I", self.take(4))[0]

    def i64(self):
        return struct.unpack("!q", self.take(8))[0]

    def double(self):
        return struct.unpack("!d", self.take(8))[0]

    def float_array(self, count):
        if count < 0 or count > MAX_POINTS:
            raise ValueError("invalid point count")
        return struct.unpack("!{}f".format(count), self.take(4 * count))

    def text(self):
        return bytes(self.take(self.u16())).decode("utf-8", errors="strict")

    def timestamp(self):
        return rospy.Time(self.i64(), self.u32())

    def done(self):
        if self.offset != len(self.payload):
            raise ValueError("unexpected trailing payload bytes")


def recv_exact(connection, size):
    chunks = bytearray()
    while len(chunks) < size:
        data = connection.recv(size - len(chunks))
        if not data:
            return None
        chunks.extend(data)
    return bytes(chunks)


class RosPublisher:
    def __init__(self, arguments):
        self.clock_pub = rospy.Publisher(arguments.clock_topic, Clock, queue_size=10)
        self.imu_pub = rospy.Publisher(arguments.imu_topic, Imu, queue_size=50)
        self.cloud_pub = rospy.Publisher(arguments.cloud_topic, PointCloud2, queue_size=3)
        self.ground_truth_pub = rospy.Publisher(arguments.ground_truth_topic, PoseStamped, queue_size=10)
        self.default_lidar_frame = arguments.lidar_frame
        self.scan_order = arguments.scan_order
        self.counts = {"clock": 0, "imu": 0, "lidar": 0, "ground_truth": 0}

    def publish(self, frame_type, payload):
        reader = Reader(payload)
        if frame_type == CLOCK:
            self.clock_pub.publish(Clock(reader.timestamp()))
            reader.done()
            self.counts["clock"] += 1
        elif frame_type == IMU:
            self.publish_imu(reader)
            self.counts["imu"] += 1
        elif frame_type == LIDAR:
            self.publish_lidar(reader)
            self.counts["lidar"] += 1
        elif frame_type == GROUND_TRUTH:
            self.publish_ground_truth(reader)
            self.counts["ground_truth"] += 1
        else:
            raise ValueError("unknown frame type {}".format(frame_type))

    def publish_imu(self, reader):
        stamp = reader.timestamp()
        frame_id = reader.text()
        values = [reader.double() for _ in range(10)]
        reader.done()
        message = Imu()
        message.header.stamp = stamp
        message.header.frame_id = frame_id or "base_link"
        message.orientation.w, message.orientation.x, message.orientation.y, message.orientation.z = values[0:4]
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = values[4:7]
        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = values[7:10]
        # Gazebo's raw IMU message can omit covariance arrays. FAST-LIO uses
        # configured process noise, so represent unspecified measurement
        # covariance as unknown instead of fabricating confidence.
        message.orientation_covariance[0] = -1.0
        message.angular_velocity_covariance[0] = -1.0
        message.linear_acceleration_covariance[0] = -1.0
        self.imu_pub.publish(message)

    def publish_lidar(self, reader):
        stamp = reader.timestamp()
        frame_id = reader.text() or self.default_lidar_frame
        angle_min = reader.double()
        _angle_max = reader.double()
        angle_step = reader.double()
        range_min = reader.double()
        range_max = reader.double()
        vertical_min = reader.double()
        _vertical_max = reader.double()
        vertical_step = reader.double()
        horizontal_count = reader.u32()
        vertical_count = reader.u32()
        range_count = reader.u32()
        if horizontal_count == 0 or vertical_count == 0 or range_count != horizontal_count * vertical_count:
            raise ValueError("inconsistent lidar dimensions {} x {} != {}".format(
                horizontal_count, vertical_count, range_count))
        ranges = reader.float_array(range_count)
        intensities = reader.float_array(range_count)
        reader.done()

        cloud_data = bytearray()
        point = struct.Struct("<ffff")
        for index, distance in enumerate(ranges):
            if not math.isfinite(distance) or distance < range_min or distance > range_max:
                continue
            if self.scan_order == "vertical-major":
                vertical_index, horizontal_index = divmod(index, horizontal_count)
            else:
                horizontal_index, vertical_index = divmod(index, vertical_count)
            horizontal_angle = angle_min + horizontal_index * angle_step
            vertical_angle = vertical_min + vertical_index * vertical_step
            horizontal_range = distance * math.cos(vertical_angle)
            cloud_data.extend(point.pack(
                horizontal_range * math.cos(horizontal_angle),
                horizontal_range * math.sin(horizontal_angle),
                distance * math.sin(vertical_angle),
                intensities[index] if math.isfinite(intensities[index]) else 1.0,
            ))

        message = PointCloud2()
        message.header.stamp = stamp
        message.header.frame_id = frame_id
        message.height = 1
        message.width = len(cloud_data) // point.size
        message.fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
            PointField("intensity", 12, PointField.FLOAT32, 1),
        ]
        message.is_bigendian = False
        message.point_step = point.size
        message.row_step = message.point_step * message.width
        message.is_dense = True
        message.data = bytes(cloud_data)
        self.cloud_pub.publish(message)

    def publish_ground_truth(self, reader):
        """Publish Gazebo truth only as a validation reference, never to PX4."""
        stamp = reader.timestamp()
        frame_id = reader.text()
        values = [reader.double() for _ in range(7)]
        reader.done()
        message = PoseStamped()
        message.header.stamp = stamp
        message.header.frame_id = frame_id
        message.pose.position.x, message.pose.position.y, message.pose.position.z = values[0:3]
        message.pose.orientation.w, message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z = values[3:7]
        self.ground_truth_pub.publish(message)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind-ip", default="127.0.0.1",
                        help="IPv4 loopback address only; default: 127.0.0.1")
    parser.add_argument("--port", type=int, default=19090)
    parser.add_argument("--clock-topic", default="/clock")
    parser.add_argument("--imu-topic", default="/gazebo_fastlio/imu")
    parser.add_argument("--cloud-topic", default="/gazebo_fastlio/points")
    parser.add_argument("--ground-truth-topic", default="/gazebo_fastlio/ground_truth_pose",
                        help="diagnostic only; never connect this topic to PX4")
    parser.add_argument("--lidar-frame", default="fastlio_lidar_link")
    parser.add_argument("--scan-order", choices=("vertical-major", "horizontal-major"),
                        default="vertical-major",
                        help="Gazebo LaserScan flattening; validate against raw scan geometry before motion tests")
    return parser.parse_args()


def main():
    arguments = parse_args()
    if arguments.bind_ip != "127.0.0.1":
        raise ValueError("this project bridge intentionally permits only 127.0.0.1")
    rospy.init_node("gazebo_ros1_sensor_receiver")
    publisher = RosPublisher(arguments)
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((arguments.bind_ip, arguments.port))
    server.listen(1)
    server.settimeout(1.0)
    rospy.loginfo("Gazebo ROS1 receiver listening on IPv4 %s:%d", arguments.bind_ip, arguments.port)

    while not rospy.is_shutdown():
        try:
            connection, peer = server.accept()
        except socket.timeout:
            continue
        rospy.loginfo("Gazebo exporter connected from %s:%d", peer[0], peer[1])
        with connection:
            try:
                while not rospy.is_shutdown():
                    raw_header = recv_exact(connection, HEADER.size)
                    if raw_header is None:
                        break
                    magic, version, frame_type, reserved, payload_size = HEADER.unpack(raw_header)
                    if magic != MAGIC or version != VERSION or reserved != 0:
                        raise ValueError("invalid bridge frame header")
                    if payload_size > MAX_PAYLOAD:
                        raise ValueError("bridge payload exceeds safety limit")
                    payload = recv_exact(connection, payload_size)
                    if payload is None:
                        break
                    publisher.publish(frame_type, payload)
            except (ValueError, struct.error, UnicodeError) as error:
                rospy.logwarn("dropping malformed Gazebo bridge connection: %s", error)
        rospy.loginfo("Gazebo exporter disconnected; waiting for reconnect")


if __name__ == "__main__":
    main()
