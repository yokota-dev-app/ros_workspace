#!/usr/bin/env python3
import argparse
from pathlib import Path

from builtin_interfaces.msg import Time
import cv2
from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
import rclpy.serialization
import rosbag2_py
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage


def ns_to_ros_time(ns: int) -> Time:
    msg = Time()
    msg.sec = int(ns // 1_000_000_000)
    msg.nanosec = int(ns % 1_000_000_000)
    return msg


def load_times_ns(times_path: Path, base_time_ns: int) -> list[int]:
    timestamps_ns: list[int] = []
    with times_path.open("r", encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if s:
                timestamps_ns.append(base_time_ns + int(round(float(s) * 1_000_000_000)))
    return timestamps_ns


def find_color_image_dir(seq_dir: Path) -> Path:
    for cand in (seq_dir / "image_2", seq_dir / "image_02"):
        if cand.is_dir():
            return cand
    raise FileNotFoundError(f"image_2 or image_02 not found in {seq_dir}")


def rotmat_to_quaternion(R: np.ndarray) -> tuple[float, float, float, float]:
    trace = np.trace(R)
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s

    q = np.array([x, y, z, w], dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm == 0.0:
        return (0.0, 0.0, 0.0, 1.0)
    q /= norm
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def load_poses(pose_file: Path) -> list[tuple[np.ndarray, tuple[float, float, float, float]]]:
    poses: list[tuple[np.ndarray, tuple[float, float, float, float]]] = []
    with pose_file.open("r", encoding="utf-8") as f:
        for line in f:
            vals = [float(v) for v in line.strip().split()]
            if not vals:
                continue
            if len(vals) != 12:
                raise ValueError(f"Expected 12 values per pose line, got {len(vals)}")
            mat = np.array(vals, dtype=np.float64).reshape(3, 4)
            quat = rotmat_to_quaternion(mat[:, :3])
            poses.append((mat[:, 3], quat))
    return poses


def bin_to_pointcloud2(bin_path: Path, stamp: Time, frame_id: str) -> PointCloud2:
    raw = np.fromfile(bin_path, dtype=np.float32)
    if raw.size % 4 != 0:
        raise ValueError(f"Invalid point cloud size in {bin_path}: {raw.size}")
    points = raw.reshape(-1, 4)

    msg = PointCloud2()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    msg.height = 1
    msg.width = int(points.shape[0])
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = msg.point_step * msg.width
    msg.data = points.tobytes()
    msg.is_dense = bool(np.isfinite(points).all())
    return msg


def image_to_ros_msg(img_path: Path, stamp: Time, frame_id: str) -> Image:
    bgr = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise RuntimeError(f"Failed to read image: {img_path}")
    h, w, c = bgr.shape
    if c != 3:
        raise RuntimeError(f"Unexpected channels {c} in {img_path}")

    msg = Image()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    msg.height = int(h)
    msg.width = int(w)
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = int(w * 3)
    msg.data = bgr.tobytes()
    return msg


def create_static_tf(stamp: Time, parent_frame: str, child_frame: str) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent_frame
    t.child_frame_id = child_frame
    t.transform.rotation.w = 1.0
    return t


def convert_all(
    seq_dir: Path,
    out_bag_dir: Path,
    pose_file: Path | None = None,
    storage_id: str = "sqlite3",
    lidar_topic: str = "/velodyne_points",
    image_topic: str = "/camera/image_color",
    pose_topic: str = "/kitti/pose",
    lidar_frame_id: str = "velodyne",
    base_frame_id: str = "base_link",
    image_frame_id: str = "camera_color_left",
    world_frame_id: str = "kitti_world",
    pose_child_frame_id: str = "camera_gray_left",
    write_tf: bool = True,
    base_time_ns: int = 1_700_000_000_000_000_000,
    max_frames: int | None = None,
) -> None:
    velodyne_dir = seq_dir / "velodyne"
    times_path = seq_dir / "times.txt"
    if not velodyne_dir.is_dir():
        raise FileNotFoundError(f"velodyne directory not found: {velodyne_dir}")
    if not times_path.is_file():
        raise FileNotFoundError(f"times.txt not found: {times_path}")

    img_dir = find_color_image_dir(seq_dir)
    bin_files = sorted(velodyne_dir.glob("*.bin"))
    img_files = sorted(img_dir.glob("*.png"))
    timestamps_ns = load_times_ns(times_path, base_time_ns)

    if not (len(bin_files) == len(img_files) == len(timestamps_ns)):
        raise RuntimeError(
            f"Count mismatch: {len(bin_files)} bins, {len(img_files)} images, {len(timestamps_ns)} times"
        )

    poses: list[tuple[np.ndarray, tuple[float, float, float, float]]] | None = None
    if pose_file is not None:
        if not pose_file.is_file():
            raise FileNotFoundError(f"Pose file not found: {pose_file}")
        poses = load_poses(pose_file)
        if len(poses) != len(timestamps_ns):
            raise RuntimeError(
                f"Pose count mismatch: {len(poses)} poses vs {len(timestamps_ns)} times"
            )

    if max_frames is not None:
        bin_files = bin_files[:max_frames]
        img_files = img_files[:max_frames]
        timestamps_ns = timestamps_ns[:max_frames]
        if poses is not None:
            poses = poses[:max_frames]

    if out_bag_dir.exists():
        raise FileExistsError(f"Output path already exists: {out_bag_dir}")

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(out_bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )

    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name=lidar_topic, type="sensor_msgs/msg/PointCloud2", serialization_format="cdr"
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            name=image_topic, type="sensor_msgs/msg/Image", serialization_format="cdr"
        )
    )

    static_transforms: list[TransformStamped] = []
    if base_frame_id != lidar_frame_id and timestamps_ns:
        static_transforms.append(
            create_static_tf(ns_to_ros_time(timestamps_ns[0]), base_frame_id, lidar_frame_id)
        )
    if static_transforms:
        writer.create_topic(
            rosbag2_py.TopicMetadata(
                name="/tf_static", type="tf2_msgs/msg/TFMessage", serialization_format="cdr"
            )
        )
        writer.write(
            "/tf_static",
            rclpy.serialization.serialize_message(TFMessage(transforms=static_transforms)),
            timestamps_ns[0],
        )

    if poses is not None:
        writer.create_topic(
            rosbag2_py.TopicMetadata(
                name=pose_topic, type="geometry_msgs/msg/PoseStamped", serialization_format="cdr"
            )
        )
        if write_tf:
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    name="/tf", type="tf2_msgs/msg/TFMessage", serialization_format="cdr"
                )
            )

    total = len(timestamps_ns)
    for idx, (bin_path, img_path, ts_ns) in enumerate(zip(bin_files, img_files, timestamps_ns)):
        stamp = ns_to_ros_time(ts_ns)

        pc_msg = bin_to_pointcloud2(bin_path, stamp, lidar_frame_id)
        writer.write(lidar_topic, rclpy.serialization.serialize_message(pc_msg), ts_ns)

        img_msg = image_to_ros_msg(img_path, stamp, image_frame_id)
        writer.write(image_topic, rclpy.serialization.serialize_message(img_msg), ts_ns)

        if poses is not None:
            t, quat = poses[idx]
            pose_msg = PoseStamped()
            pose_msg.header = Header(stamp=stamp, frame_id=world_frame_id)
            pose_msg.pose.position.x = float(t[0])
            pose_msg.pose.position.y = float(t[1])
            pose_msg.pose.position.z = float(t[2])
            pose_msg.pose.orientation.x = quat[0]
            pose_msg.pose.orientation.y = quat[1]
            pose_msg.pose.orientation.z = quat[2]
            pose_msg.pose.orientation.w = quat[3]
            writer.write(pose_topic, rclpy.serialization.serialize_message(pose_msg), ts_ns)

            if write_tf:
                tf_stamped = TransformStamped()
                tf_stamped.header.stamp = stamp
                tf_stamped.header.frame_id = world_frame_id
                tf_stamped.child_frame_id = pose_child_frame_id
                tf_stamped.transform.translation.x = float(t[0])
                tf_stamped.transform.translation.y = float(t[1])
                tf_stamped.transform.translation.z = float(t[2])
                tf_stamped.transform.rotation.x = quat[0]
                tf_stamped.transform.rotation.y = quat[1]
                tf_stamped.transform.rotation.z = quat[2]
                tf_stamped.transform.rotation.w = quat[3]
                writer.write(
                    "/tf",
                    rclpy.serialization.serialize_message(TFMessage(transforms=[tf_stamped])),
                    ts_ns,
                )

        if (idx + 1) % 500 == 0 or (idx + 1) == total:
            print(f"Written {idx + 1}/{total} frames...")

    print(f"Done. Saved unified rosbag2 to: {out_bag_dir}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Convert KITTI LiDAR, color camera, and poses into a single ROS 2 bag"
    )
    parser.add_argument("--seq-dir", required=True, type=Path, help="e.g. .../dataset/sequences/00")
    parser.add_argument("--pose-file", type=Path, default=None, help="e.g. .../dataset/poses/00.txt")
    parser.add_argument("--out", required=True, type=Path, help="Output rosbag2 directory path")
    parser.add_argument("--storage", default="sqlite3", choices=["sqlite3", "mcap"])
    parser.add_argument("--lidar-topic", default="/velodyne_points")
    parser.add_argument("--image-topic", default="/camera/image_color")
    parser.add_argument("--pose-topic", default="/kitti/pose")
    parser.add_argument("--lidar-frame-id", default="velodyne")
    parser.add_argument("--base-frame-id", default="base_link")
    parser.add_argument("--image-frame-id", default="camera_color_left")
    parser.add_argument("--world-frame-id", default="kitti_world")
    parser.add_argument("--pose-child-frame-id", default="camera_gray_left")
    parser.add_argument("--no-tf", action="store_true", help="Do not write pose transforms to /tf")
    parser.add_argument("--base-time-ns", type=int, default=1_700_000_000_000_000_000)
    parser.add_argument("--max-frames", type=int, default=None)
    args = parser.parse_args()

    convert_all(
        seq_dir=args.seq_dir,
        out_bag_dir=args.out,
        pose_file=args.pose_file,
        storage_id=args.storage,
        lidar_topic=args.lidar_topic,
        image_topic=args.image_topic,
        pose_topic=args.pose_topic,
        lidar_frame_id=args.lidar_frame_id,
        base_frame_id=args.base_frame_id,
        image_frame_id=args.image_frame_id,
        world_frame_id=args.world_frame_id,
        pose_child_frame_id=args.pose_child_frame_id,
        write_tf=not args.no_tf,
        base_time_ns=args.base_time_ns,
        max_frames=args.max_frames,
    )


if __name__ == "__main__":
    main()