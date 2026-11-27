import multiprocessing as mp
import os
from pathlib import Path
from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation


# ==========================================
# 1. MCAPファイルからのデータ読み込み関数
# ==========================================
def load_kitti_mcap(bag_dir: str):
    clouds = []
    gt_poses = []

    print(f"Loading MCAP from: {bag_dir} ...")
    with AnyReader([Path(bag_dir)]) as reader:
        vel_conns = [
            c for c in reader.connections if c.topic == "/velodyne_points"
        ]
        for conn, timestamp, rawdata in reader.messages(connections=vel_conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            step_floats = msg.point_step // 4
            raw_pts = np.frombuffer(msg.data, dtype=np.float32).reshape(
                -1, step_floats
            )
            xyz = raw_pts[:, :3].astype(np.float64)
            valid = np.isfinite(xyz).all(axis=1) & (
                np.linalg.norm(xyz, axis=1) > 0.5
            )
            clouds.append(xyz[valid])

        pose_conns = [c for c in reader.connections if c.topic == "/kitti/pose"]
        for conn, timestamp, rawdata in reader.messages(connections=pose_conns):
            msg = reader.deserialize(rawdata, conn.msgtype)
            p = msg.pose.position
            q = msg.pose.orientation
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            T[:3, 3] = [p.x, p.y, p.z]
            gt_poses.append(T)

    print(
        f"Loaded {len(clouds)} point clouds and {len(gt_poses)} ground truth"
        " poses."
    )
    return clouds, gt_poses


# ==========================================
# 2. ICPによるループ相対姿勢の精密計算
# ==========================================
def compute_loop_icp(
    source_pts, target_pts, init_source_pose, init_target_pose, voxel_size=0.5
):
    init_rel_pose = np.linalg.inv(init_target_pose) @ init_source_pose

    src_pcd = o3d.geometry.PointCloud()
    src_pcd.points = o3d.utility.Vector3dVector(source_pts)
    src_pcd = src_pcd.voxel_down_sample(voxel_size)

    tgt_pcd = o3d.geometry.PointCloud()
    tgt_pcd.points = o3d.utility.Vector3dVector(target_pts)
    tgt_pcd = tgt_pcd.voxel_down_sample(voxel_size)
    tgt_pcd.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size * 2, max_nn=30)
    )

    reg = o3d.pipelines.registration.registration_icp(
        src_pcd,
        tgt_pcd,
        max_correspondence_distance=1.5,
        init=init_rel_pose,
        estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
    )

    if reg.fitness > 0.65:
        return True, reg.transformation
    return False, None


# ==========================================
# 3. GTSAM専用ワーカープロセス (ファイル経由で安全に受け渡し)
# ==========================================
def _gtsam_worker(keyframes_poses, odom_edges, loop_edges, out_npy_path):
    import gtsam

    graph = gtsam.NonlinearFactorGraph()
    initial_estimate = gtsam.Values()

    odom_noise = gtsam.noiseModel.Diagonal.Sigmas(
        np.array([0.05, 0.05, 0.05, 0.1, 0.1, 0.1])
    )
    # 外れ値（誤検出ループ）に強いHuberロバストカーネルを適用
    base_loop_noise = gtsam.noiseModel.Diagonal.Sigmas(
        np.array([0.05, 0.05, 0.05, 0.1, 0.1, 0.1])
    )
    loop_noise = gtsam.noiseModel.Robust.Create(
        gtsam.noiseModel.mEstimator.Huber.Create(1.0), base_loop_noise
    )
    prior_noise = gtsam.noiseModel.Diagonal.Sigmas(np.ones(6) * 1e-6)

    for kf_id, pose in enumerate(keyframes_poses):
        initial_estimate.insert(kf_id, gtsam.Pose3(pose))
        if kf_id == 0:
            graph.add(gtsam.PriorFactorPose3(0, gtsam.Pose3(pose), prior_noise))

    for prev_id, curr_id, rel_pose in odom_edges:
        graph.add(
            gtsam.BetweenFactorPose3(
                prev_id, curr_id, gtsam.Pose3(rel_pose), odom_noise
            )
        )

    for prev_id, curr_id, rel_loop_pose in loop_edges:
        graph.add(
            gtsam.BetweenFactorPose3(
                prev_id, curr_id, gtsam.Pose3(rel_loop_pose), loop_noise
            )
        )

    params = gtsam.LevenbergMarquardtParams()
    params.setMaxIterations(100)
    optimizer = gtsam.LevenbergMarquardtOptimizer(
        graph, initial_estimate, params
    )
    result = optimizer.optimize()

    optimized_poses = np.array(
        [result.atPose3(i).matrix() for i in range(len(keyframes_poses))]
    )
    np.save(out_npy_path, optimized_poses)


# ==========================================
# 4. メインSLAMパイプライン
# ==========================================
def main():
    bag_path = "kitti_00_100frames_bag/"
    clouds, gt_poses = load_kitti_mcap(bag_path)

    # --- フロントエンド: KISS-ICP ---
    config = load_config(None)
    config.data.max_range = 100.0
    config.data.min_range = 2.0
    config.data.deskew = False
    config.mapping.voxel_size = 1.0
    odometry = KissICP(config=config)

    odom_poses = []
    keyframes = []
    keyframe_dist_thresh = 2.0

    print("Running KISS-ICP Odometry...")
    for i, pts in enumerate(clouds):
        timestamps = np.zeros(len(pts))
        odometry.register_frame(pts, timestamps)
        curr_pose = (
            odometry.poses[-1].copy()
            if hasattr(odometry, "poses")
            else odometry.last_pose.copy()
        )
        odom_poses.append(curr_pose)

        if len(keyframes) == 0:
            keyframes.append(
                {"id": 0, "frame": i, "pose": curr_pose, "pts": pts}
            )
        else:
            last_kf_pose = keyframes[-1]["pose"]
            dist = np.linalg.norm(curr_pose[:3, 3] - last_kf_pose[:3, 3])
            if dist >= keyframe_dist_thresh:
                keyframes.append({
                    "id": len(keyframes),
                    "frame": i,
                    "pose": curr_pose,
                    "pts": pts,
                })

    print(f"Extracted {len(keyframes)} keyframes.")

    # --- バックエンド: エッジ抽出 & GTSAMプロセスでの最適化 ---
    keyframes_poses = [kf["pose"] for kf in keyframes]
    odom_edges = []
    loop_edges = []

    for kf in keyframes:
        kf_id = kf["id"]
        pose = kf["pose"]
        pts = kf["pts"]

        if kf_id > 0:
            prev_pose = keyframes[kf_id - 1]["pose"]
            rel_pose = np.linalg.inv(prev_pose) @ pose
            odom_edges.append((kf_id - 1, kf_id, rel_pose))

        # ループ候補探索（直近15キーフレームは除外し、1キーフレームにつき最も近い1つだけ採用）
        best_loop = None
        min_dist = 8.0
        for prev_id in range(0, kf_id - 15):
            prev_kf = keyframes[prev_id]
            prev_pose = prev_kf["pose"]
            dist = np.linalg.norm(pose[:3, 3] - prev_pose[:3, 3])

            if dist < min_dist:
                success, rel_loop_pose = compute_loop_icp(
                    pts, prev_kf["pts"], pose, prev_pose
                )
                if success:
                    min_dist = dist
                    best_loop = (prev_id, kf_id, rel_loop_pose, dist)

        if best_loop is not None:
            prev_id, curr_id, rel_loop_pose, dist = best_loop
            print(
                f"Loop detected! Keyframe {curr_id} <-> {prev_id}"
                f" (dist={dist:.2f}m)"
            )
            loop_edges.append((prev_id, curr_id, rel_loop_pose))

    print(f"Optimizing pose graph with {len(loop_edges)} loop closures...")
    tmp_npy = "/tmp/gtsam_optimized_poses.npy"
    if os.path.exists(tmp_npy):
        os.remove(tmp_npy)

    ctx = mp.get_context("spawn")
    p = ctx.Process(
        target=_gtsam_worker,
        args=(keyframes_poses, odom_edges, loop_edges, tmp_npy),
    )
    p.start()
    p.join()

    if p.exitcode != 0 or not os.path.exists(tmp_npy):
        raise RuntimeError(
            f"GTSAM worker failed with exit code {p.exitcode} (e.g., segfault)."
        )

    optimized_poses = list(np.load(tmp_npy))
    print("Pose graph optimization completed!")

    # --- 3D地図の生成と保存 (.ply) ---
    global_map = o3d.geometry.PointCloud()
    for kf, opt_pose in zip(keyframes, optimized_poses):
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(kf["pts"])
        pcd = pcd.voxel_down_sample(0.3)
        pcd.transform(opt_pose)
        global_map += pcd
    global_map = global_map.voxel_down_sample(0.3)
    o3d.io.write_point_cloud("map_optimized.ply", global_map)
    print("Saved 3D point cloud map to 'map_optimized.ply'")

    # --- 軌跡の可視化 (XY平面) ---
    odom_xy = np.array([p[:2, 3] for p in odom_poses])
    opt_xy = np.array([p[:2, 3] for p in optimized_poses])

    plt.figure(figsize=(8, 8))
    plt.plot(
        odom_xy[:, 0], odom_xy[:, 1], "--", label="KISS-ICP Odometry", alpha=0.7
    )
    plt.plot(
        opt_xy[:, 0],
        opt_xy[:, 1],
        "-o",
        markersize=3,
        label="Optimized SLAM (GTSAM)",
    )

    if len(gt_poses) > 0:
        T_align = odom_poses @ np.linalg.inv(gt_poses)
        gt_aligned = [T_align @ p for p in gt_poses]
        gt_xy = np.array([p[:2, 3] for p in gt_aligned])
        plt.plot(
            gt_xy[:, 0], gt_xy[:, 1], ":", label="Ground Truth (/kitti/pose)"
        )

    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("KITTI LiDAR SLAM Trajectory")
    plt.legend()
    plt.axis("equal")
    plt.grid(True)
    plt.savefig("trajectory.png")
    print("Saved trajectory plot to 'trajectory.png'")


if __name__ == "__main__":
    main()
