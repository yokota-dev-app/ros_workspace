#!/usr/bin/env python3
import argparse
import calendar
import heapq
import re
from datetime import datetime
from pathlib import Path
from typing import Iterator

import cv2
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
import numpy as np
import rclpy.serialization
import rosbag2_py
from sensor_msgs.msg import (
    Image,
    Imu,
    NavSatFix,
    NavSatStatus,
    PointCloud2,
    PointField,
)
from std_msgs.msg import Float64MultiArray, Header, MultiArrayDimension


OXTS_FIELDS = (
    "lat",
    "lon",
    "alt",
    "roll",
    "pitch",
    "yaw",
    "vn",
    "ve",
    "vf",
    "vl",
    "vu",
    "ax",
    "ay",
    "az",
    "af",
    "al",
    "au",
    "wx",
    "wy",
    "wz",
    "wf",
    "wl",
    "wu",
    "pos_accuracy",
    "vel_accuracy",
    "navstat",
    "numsats",
    "posmode",
    "velmode",
    "orimode",
)

TIMESTAMP_PATTERN = re.compile(
    r"^(?P<whole>\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2})(?:\.(?P<fraction>\d{1,9}))?$"
)


def parse_kitti_timestamp_ns(value: str, path: Path, line_number: int) -> int:
    match = TIMESTAMP_PATTERN.fullmatch(value.strip())
    if match is None:
        raise ValueError(f"Invalid KITTI timestamp at {path}:{line_number}: {value!r}")

    whole_seconds = calendar.timegm(
        datetime.strptime(match.group("whole"), "%Y-%m-%d %H:%M:%S").timetuple()
    )
    fraction = (match.group("fraction") or "").ljust(9, "0")
    return whole_seconds * 1_000_000_000 + int(fraction or "0")


def load_timestamps_ns(path: Path) -> list[int]:
    timestamps: list[int] = []
    with path.open("r", encoding="utf-8") as timestamp_file:
        for line_number, line in enumerate(timestamp_file, start=1):
            if line.strip():
                timestamps.append(parse_kitti_timestamp_ns(line, path, line_number))

    if any(current < previous for previous, current in zip(timestamps, timestamps[1:])):
        raise ValueError(f"Timestamps are not in chronological order: {path}")
    return timestamps


def ns_to_ros_time(timestamp_ns: int) -> Time:
    stamp = Time()
    stamp.sec = timestamp_ns // 1_000_000_000
    stamp.nanosec = timestamp_ns % 1_000_000_000
    return stamp


def load_oxts_rows(data_dir: Path) -> list[tuple[float, ...]]:
    files = sorted(data_dir.glob("*.txt"))
    rows: list[tuple[float, ...]] = []
    for path in files:
        values = tuple(float(value) for value in path.read_text(encoding="utf-8").split())
        if len(values) != len(OXTS_FIELDS):
            raise ValueError(
                f"Expected {len(OXTS_FIELDS)} OXTS values in {path}, got {len(values)}"
            )
        if not all(np.isfinite(values)):
            raise ValueError(f"Non-finite OXTS value in {path}")
        rows.append(values)
    return rows


def read_pointcloud(path: Path, timestamp_ns: int, frame_id: str) -> PointCloud2:
    raw = np.fromfile(path, dtype="<f4")
    if raw.size % 4:
        raise ValueError(f"Invalid point cloud size in {path}: {raw.size}")
    points = raw.reshape(-1, 4)

    message = PointCloud2()
    message.header = Header(stamp=ns_to_ros_time(timestamp_ns), frame_id=frame_id)
    message.height = 1
    message.width = int(points.shape[0])
    message.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    message.is_bigendian = False
    message.point_step = 16
    message.row_step = message.point_step * message.width
    message.data = points.tobytes()
    message.is_dense = bool(np.isfinite(points).all())
    return message


def read_color_image(path: Path, timestamp_ns: int, frame_id: str) -> Image:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"Failed to read image: {path}")

    height, width, channels = image.shape
    if channels != 3:
        raise RuntimeError(f"Expected a 3-channel color image in {path}, got {channels}")

    message = Image()
    message.header = Header(stamp=ns_to_ros_time(timestamp_ns), frame_id=frame_id)
    message.height = height
    message.width = width
    message.encoding = "bgr8"
    message.is_bigendian = 0
    message.step = width * channels
    message.data = image.tobytes()
    return message


def euler_to_quaternion(
    roll: float, pitch: float, yaw: float
) -> tuple[float, float, float, float]:
    cr, sr = np.cos(roll / 2.0), np.sin(roll / 2.0)
    cp, sp = np.cos(pitch / 2.0), np.sin(pitch / 2.0)
    cy, sy = np.cos(yaw / 2.0), np.sin(yaw / 2.0)
    return (
        float(sr * cp * cy - cr * sp * sy),
        float(cr * sp * cy + sr * cp * sy),
        float(cr * cp * sy - sr * sp * cy),
        float(cr * cp * cy + sr * sp * sy),
    )


def make_oxts_messages(
    values: tuple[float, ...], timestamp_ns: int, frame_id: str
) -> tuple[Imu, TwistStamped, NavSatFix, Float64MultiArray]:
    data = dict(zip(OXTS_FIELDS, values))
    header = Header(stamp=ns_to_ros_time(timestamp_ns), frame_id=frame_id)

    imu = Imu()
    imu.header = header
    quaternion = euler_to_quaternion(data["roll"], data["pitch"], data["yaw"])
    (
        imu.orientation.x,
        imu.orientation.y,
        imu.orientation.z,
        imu.orientation.w,
    ) = quaternion
    imu.angular_velocity.x = data["wx"]
    imu.angular_velocity.y = data["wy"]
    imu.angular_velocity.z = data["wz"]
    imu.linear_acceleration.x = data["ax"]
    imu.linear_acceleration.y = data["ay"]
    imu.linear_acceleration.z = data["az"]

    twist = TwistStamped()
    twist.header = header
    twist.twist.linear.x = data["vf"]
    twist.twist.linear.y = data["vl"]
    twist.twist.linear.z = data["vu"]
    twist.twist.angular.x = data["wf"]
    twist.twist.angular.y = data["wl"]
    twist.twist.angular.z = data["wu"]

    fix = NavSatFix()
    fix.header = header
    fix.status.status = NavSatStatus.STATUS_FIX
    fix.status.service = NavSatStatus.SERVICE_GPS
    fix.latitude = data["lat"]
    fix.longitude = data["lon"]
    fix.altitude = data["alt"]

    raw = Float64MultiArray()
    raw.layout.dim = [
        MultiArrayDimension(
            label=",".join(OXTS_FIELDS), size=len(OXTS_FIELDS), stride=len(OXTS_FIELDS)
        )
    ]
    raw.data = list(values)
    return imu, twist, fix, raw


def stream_events(
    kind: str, files: list[Path], timestamps_ns: list[int]
) -> Iterator[tuple[int, str, Path, int]]:
    for index, (path, timestamp_ns) in enumerate(zip(files, timestamps_ns)):
        yield timestamp_ns, kind, path, index


def create_topic(writer: rosbag2_py.SequentialWriter, name: str, message_type: str) -> None:
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name=name, type=message_type, serialization_format="cdr"
        )
    )


def convert_drive(
    drive_dir: Path,
    out_bag_dir: Path,
    image_camera: str = "image_02",
    storage_id: str = "sqlite3",
    max_messages: int | None = None,
    lidar_topic: str = "/velodyne_points",
    image_topic: str = "/camera/image_color",
    lidar_frame_id: str = "velodyne",
    image_frame_id: str = "camera_color_left",
    oxts_frame_id: str = "base_link",
) -> None:
    image_dir = drive_dir / image_camera / "data"
    lidar_dir = drive_dir / "velodyne_points" / "data"
    oxts_dir = drive_dir / "oxts" / "data"
    streams = (
        ("velodyne_points", lidar_dir, drive_dir / "velodyne_points" / "timestamps.txt"),
        (image_camera, image_dir, drive_dir / image_camera / "timestamps.txt"),
        ("oxts", oxts_dir, drive_dir / "oxts" / "timestamps.txt"),
    )

    loaded: dict[str, tuple[list[Path], list[int]]] = {}
    for kind, data_dir, timestamps_path in streams:
        if not data_dir.is_dir():
            raise FileNotFoundError(f"Data directory not found: {data_dir}")
        if not timestamps_path.is_file():
            raise FileNotFoundError(f"Timestamp file not found: {timestamps_path}")
        if kind == "velodyne_points":
            pattern = "*.bin"
        elif kind == image_camera:
            pattern = "*.png"
        else:
            pattern = "*.txt"
        files = sorted(data_dir.glob(pattern))
        timestamps = load_timestamps_ns(timestamps_path)
        if len(files) != len(timestamps):
            raise RuntimeError(
                f"Count mismatch for {kind}: {len(files)} data files, "
                f"{len(timestamps)} timestamps"
            )
        loaded[kind] = files, timestamps

    oxts_rows = load_oxts_rows(oxts_dir)
    oxts_timestamps = loaded["oxts"][1]
    if len(oxts_rows) != len(oxts_timestamps):
        raise RuntimeError(
            f"Count mismatch for OXTS: {len(oxts_rows)} data files, "
            f"{len(oxts_timestamps)} timestamps"
        )
    if out_bag_dir.exists():
        raise FileExistsError(f"Output path already exists: {out_bag_dir}")

    event_streams = [
        stream_events(kind, files, timestamps)
        for kind, (files, timestamps) in loaded.items()
    ]
    events = heapq.merge(*event_streams, key=lambda event: event[0])

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(out_bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    create_topic(writer, lidar_topic, "sensor_msgs/msg/PointCloud2")
    create_topic(writer, image_topic, "sensor_msgs/msg/Image")
    create_topic(writer, "/oxts/imu", "sensor_msgs/msg/Imu")
    create_topic(writer, "/oxts/twist", "geometry_msgs/msg/TwistStamped")
    create_topic(writer, "/oxts/navsat_fix", "sensor_msgs/msg/NavSatFix")
    create_topic(writer, "/oxts/raw", "std_msgs/msg/Float64MultiArray")

    written = 0
    for timestamp_ns, kind, path, index in events:
        if max_messages is not None and written >= max_messages:
            break
        if kind == "velodyne_points":
            message = read_pointcloud(path, timestamp_ns, lidar_frame_id)
            writer.write(
                lidar_topic,
                rclpy.serialization.serialize_message(message),
                timestamp_ns,
            )
        elif kind == image_camera:
            message = read_color_image(path, timestamp_ns, image_frame_id)
            writer.write(
                image_topic,
                rclpy.serialization.serialize_message(message),
                timestamp_ns,
            )
        else:
            imu, twist, fix, raw = make_oxts_messages(
                oxts_rows[index], timestamp_ns, oxts_frame_id
            )
            for topic, message in (
                ("/oxts/imu", imu),
                ("/oxts/twist", twist),
                ("/oxts/navsat_fix", fix),
                ("/oxts/raw", raw),
            ):
                writer.write(topic, rclpy.serialization.serialize_message(message), timestamp_ns)

        written += 1
        if written % 500 == 0:
            print(f"Written {written} sensor records...")

    print(f"Done. Wrote {written} sensor records to: {out_bag_dir}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Convert a KITTI raw drive's color image, OXTS, and LiDAR to ROS 2 bag"
    )
    parser.add_argument("--drive-dir", required=True, type=Path, help="KITTI raw drive directory")
    parser.add_argument("--out", required=True, type=Path, help="Output rosbag2 directory")
    parser.add_argument(
        "--image-camera",
        choices=("image_02", "image_03"),
        default="image_02",
        help="Rectified color camera to include (default: image_02, left)",
    )
    parser.add_argument("--storage", choices=("sqlite3", "mcap"), default="sqlite3")
    parser.add_argument("--max-messages", type=int, default=None, help="Write only the first N sensor records")
    parser.add_argument("--lidar-topic", default="/velodyne_points")
    parser.add_argument("--image-topic", default="/camera/image_color")
    parser.add_argument("--lidar-frame-id", default="velodyne")
    parser.add_argument("--image-frame-id", default="camera_color_left")
    parser.add_argument("--oxts-frame-id", default="base_link")
    args = parser.parse_args()
    if args.max_messages is not None and args.max_messages < 1:
        parser.error("--max-messages must be greater than zero")

    convert_drive(
        drive_dir=args.drive_dir,
        out_bag_dir=args.out,
        image_camera=args.image_camera,
        storage_id=args.storage,
        max_messages=args.max_messages,
        lidar_topic=args.lidar_topic,
        image_topic=args.image_topic,
        lidar_frame_id=args.lidar_frame_id,
        image_frame_id=args.image_frame_id,
        oxts_frame_id=args.oxts_frame_id,
    )


if __name__ == "__main__":
    main()
