import gc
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
# 1. 軽量バイナリPLY / PCD書き出し & ボクセル間引き
# ==========================================
def save_xyzi_ply(filename: str, xyz: np.ndarray, intensity: np.ndarray):
    """x, y, z, intensity (各float32、計16バイト/点) のバイナリPLYを直接書き出す"""
    n_points = len(xyz)
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"element vertex {n_points}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property float intensity\n"
        "end_header\n"
    )

    dtype = np.dtype([
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
    ])
    vertices = np.empty(n_points, dtype=dtype)
    vertices["x"] = xyz[:, 0]
    vertices["y"] = xyz[:, 1]
    vertices["z"] = xyz[:, 2]
    vertices["intensity"] = intensity.ravel()

    with open(filename, "wb") as f:
        f.write(header.encode("ascii"))
        vertices.tofile(f)


def save_xyzi_pcd(filename: str, xyz: np.ndarray, intensity: np.ndarray):
    """PCL/ROS 2標準の PointXYZI 形式 (バイナリPCD v0.7) を直接書き出す"""
    n_points = len(xyz)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {n_points}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n_points}\n"
        "DATA binary\n"
    )

    dtype = np.dtype([
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
    ])
    vertices = np.empty(n_points, dtype=dtype)
    vertices["x"] = xyz[:, 0]
    vertices["y"] = xyz[:, 1]
    vertices["z"] = xyz[:, 2]
    vertices["intensity"] = intensity.ravel()

    with open(filename, "wb") as f:
        f.write(header.encode("ascii"))
        vertices.tofile(f)


def voxel_downsample_xyzi(
    xyz: np.ndarray, intensity: np.ndarray, voxel_size: float = 0.3
):
    """座標(x, y, z)と反射強度(intensity)をボクセル単位で同時に平均化する"""
    if len(xyz) == 0:
        return xyz.astype(np.float32), intensity.ravel().astype(np.float32)

    voxel_indices = np.floor(xyz / voxel_size).astype(np.int64)
    _, inverse_indices, counts = np.unique(
        voxel_indices, axis=0, return_inverse=True, return_counts=True
    )

    inv = inverse_indices.ravel()
    counts_f = counts.astype(np.float32)
    inten = intensity.ravel().astype(np.float32)

    ds_x = np.bincount(inv, weights=xyz[:, 0]) / counts_f
    ds_y = np.bincount(inv, weights=xyz[:, 1]) / counts_f
    ds_z = np.bincount(inv, weights=xyz[:, 2]) / counts_f
    ds_intensity = np.bincount(inv, weights=inten) / counts_f

    ds_xyz = np.column_stack([ds_x, ds_y, ds_z]).astype(np.float32)
    return ds_xyz, ds_intensity.astype(np.float32)


# ==========================================
# 2. MCAPファイルからのデータ読み込み関数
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
            field_names = [f.name for f in msg.fields]
            step_floats = msg.point_step // 4
            raw_pts = np.frombuffer(msg.data, dtype=np.float32).reshape(
                -1, step_floats
            )

            xyz = raw_pts[:, :3]

            if "intensity" in field_names:
                f_idx = next(
                    f.offset // 4 for f in msg.fields if f.name == "intensity"
                )
                intensity = raw_pts[:, f_idx : f_idx + 1]
            elif step_floats >= 4:
                intensity = raw_pts[:, 3:4]
            else:
                intensity = np.zeros((len(xyz), 1), dtype=np.float32)

            valid = np.isfinite(xyz).all(axis=1) & (
                np.linalg.norm(xyz, axis=1) > 0.5
            )
            xyzi = np.hstack([xyz[valid], intensity[valid]]).astype(np.float32)
            clouds.append(xyzi)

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
        f"Loaded {len(clouds)} point clouds (with intensity) and"
        f" {len(gt_poses)} ground truth poses."
    )
    return clouds, gt_poses


# ==========================================
# 3. サブマップ構築 & 2段階精密ICP (誤検出フィルタ付き)
# ==========================================
def build_local_submap(keyframes, center_idx: int, window: int = 5):
    """center_idx の前後 window フレームを center_idx 座標系に統合した密なサブマップを生成"""
    center_pose_inv = np.linalg.inv(keyframes[center_idx]["pose"])
    start_idx = max(0, center_idx - window)
    end_idx = min(len(keyframes), center_idx + window + 1)

    sub_points = []
    for idx in range(start_idx, end_idx):
        rel_T = center_pose_inv @ keyframes[idx]["pose"]
        pts = keyframes[idx]["pts"][:, :3].astype(np.float64)
        pts_tf = (pts @ rel_T[:3, :3].T) + rel_T[:3, 3]
        sub_points.append(pts_tf)

    return np.vstack(sub_points)


def compute_submap_loop_icp(
    source_pts,
    target_submap_pts,
    init_source_pose,
    init_target_pose,
    voxel_size=0.4,
):
    """
    Scan-to-Submap の2段階 Point-to-Plane ICP。
    厳格な fitness / inlier_rmse / 姿勢変化量チェックにより誤マッチングを排除する。
    """
    init_rel_pose = np.linalg.inv(init_target_pose) @ init_source_pose

    src_pcd = o3d.geometry.PointCloud()
    src_pcd.points = o3d.utility.Vector3dVector(
        source_pts[:, :3].astype(np.float64)
    )
    src_pcd = src_pcd.voxel_down_sample(voxel_size)

    tgt_pcd = o3d.geometry.PointCloud()
    tgt_pcd.points = o3d.utility.Vector3dVector(target_submap_pts)
    tgt_pcd = tgt_pcd.voxel_down_sample(voxel_size)
    tgt_pcd.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size * 2.5, max_nn=30)
    )

    # 第1段階: 粗い探索距離 (1.5m) で大まかに収束
    reg_coarse = o3d.pipelines.registration.registration_icp(
        src_pcd,
        tgt_pcd,
        max_correspondence_distance=1.5,
        init=init_rel_pose,
        estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=30
        ),
    )

    # 第2段階: 狭い探索距離 (0.6m) で壁・路面を精密合わせ込み
    reg_fine = o3d.pipelines.registration.registration_icp(
        src_pcd,
        tgt_pcd,
        max_correspondence_distance=0.6,
        init=reg_coarse.transformation,
        estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=50
        ),
    )

    # 幾何学的整合性チェック: 初期オドメトリ相対姿勢から極端に飛びすぎていないか確認
    delta_T = np.linalg.inv(init_rel_pose) @ reg_fine.transformation
    delta_trans = np.linalg.norm(delta_T[:3, 3])
    delta_rot_deg = np.degrees(
        np.linalg.norm(Rotation.from_matrix(delta_T[:3, :3]).as_rotvec())
    )

    # 厳格な採用基準 (重なり率 >= 0.78, RMSE <= 0.32m, 補正量の上限チェック)
    is_valid = (
        reg_fine.fitness >= 0.78
        and reg_fine.inlier_rmse <= 0.32
        and delta_trans < 6.0
        and delta_rot_deg < 25.0
    )

    if is_valid:
        return True, reg_fine.transformation, reg_fine.fitness, reg_fine.inlier_rmse
    return False, None, reg_fine.fitness, reg_fine.inlier_rmse


# ==========================================
# 4. GTSAM専用ワーカープロセス (局所形状重視 + Cauchyロバストカーネル)
# ==========================================
def _gtsam_worker(keyframes_poses, odom_edges, loop_edges, out_npy_path):
    import gtsam

    graph = gtsam.NonlinearFactorGraph()
    initial_estimate = gtsam.Values()

    # KISS-ICPの局所オドメトリは高精度なためノイズを小さく設定（道路の局所的な歪みを防止）
    odom_noise = gtsam.noiseModel.Diagonal.Sigmas(
        np.array([0.01, 0.01, 0.01, 0.03, 0.03, 0.03])
    )
    # ループエッジはオドメトリよりやや緩めの重み＋外れ値耐性の高いCauchyカーネルを適用
    base_loop_noise = gtsam.noiseModel.Diagonal.Sigmas(
        np.array([0.03, 0.03, 0.03, 0.10, 0.10, 0.10])
    )
    loop_noise = gtsam.noiseModel.Robust.Create(
        gtsam.noiseModel.mEstimator.Cauchy.Create(0.5), base_loop_noise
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
    params.setMaxIterations(150)
    optimizer = gtsam.LevenbergMarquardtOptimizer(
        graph, initial_estimate, params
    )
    result = optimizer.optimize()

    optimized_poses = np.array(
        [result.atPose3(i).matrix() for i in range(len(keyframes_poses))]
    )
    np.save(out_npy_path, optimized_poses)


# ==========================================
# 5. メインSLAMパイプライン
# ==========================================
def main():
    bag_path = "kitti_00_all_bag/"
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
    for i, xyzi in enumerate(clouds):
        xyz_f64 = xyzi[:, :3].astype(np.float64)
        timestamps = np.zeros(len(xyz_f64))
        odometry.register_frame(xyz_f64, timestamps)
        curr_pose = (
            odometry.poses[-1].copy()
            if hasattr(odometry, "poses")
            else odometry.last_pose.copy()
        )
        odom_poses.append(curr_pose)

        is_kf = False
        if len(keyframes) == 0:
            is_kf = True
        else:
            last_kf_pose = keyframes[-1]["pose"]
            dist = np.linalg.norm(curr_pose[:3, 3] - last_kf_pose[:3, 3])
            if dist >= keyframe_dist_thresh:
                is_kf = True

        if is_kf:
            ds_xyz, ds_int = voxel_downsample_xyzi(
                xyzi[:, :3], xyzi[:, 3], voxel_size=0.2
            )
            ds_xyzi = np.hstack([ds_xyz, ds_int[:, None]])
            keyframes.append({
                "id": len(keyframes),
                "frame": i,
                "pose": curr_pose,
                "pts": ds_xyzi,
            })

    del clouds
    gc.collect()
    print(f"Extracted {len(keyframes)} keyframes.")

    # --- バックエンド: サブマップICP + 時間的連続性フィルタ ---
    keyframes_poses = [kf["pose"] for kf in keyframes]
    odom_edges = []
    raw_loop_candidates = []  # (prev_id, curr_id, rel_pose, dist, fitness, rmse)
    submap_cache = {}

    for kf in keyframes:
        kf_id = kf["id"]
        pose = kf["pose"]
        xyzi = kf["pts"]

        if kf_id > 0:
            prev_pose = keyframes[kf_id - 1]["pose"]
            rel_pose = np.linalg.inv(prev_pose) @ pose
            odom_edges.append((kf_id - 1, kf_id, rel_pose))

        # 近接する過去キーフレームから最も近い候補を探索
        best_cand = None
        min_dist = 10.0
        for prev_id in range(0, kf_id - 20):
            prev_pose = keyframes[prev_id]["pose"]
            dist = np.linalg.norm(pose[:3, 3] - prev_pose[:3, 3])
            if dist < min_dist:
                min_dist = dist
                best_cand = (prev_id, dist)

        if best_cand is not None:
            prev_id, dist = best_cand
            if prev_id not in submap_cache:
                submap_cache[prev_id] = build_local_submap(
                    keyframes, prev_id, window=5
                )

            success, rel_loop_pose, fitness, rmse = compute_submap_loop_icp(
                xyzi, submap_cache[prev_id], pose, keyframes[prev_id]["pose"]
            )
            if success:
                raw_loop_candidates.append(
                    (prev_id, kf_id, rel_loop_pose, dist, fitness, rmse)
                )

    # 時間的連続性フィルタ: 前後3キーフレーム以内に同様のループ検出があるものだけを採用（単発の誤検出を除去）
    loop_edges = []
    valid_curr_ids = {c[1] for c in raw_loop_candidates}
    for prev_id, curr_id, rel_loop_pose, dist, fitness, rmse in raw_loop_candidates:
        has_neighbor = any(
            (curr_id + offset) in valid_curr_ids
            for offset in (-3, -2, -1, 1, 2, 3)
        )
        if has_neighbor:
            print(
                f"Verified Loop: KF {curr_id} <-> {prev_id} "
                f"(dist={dist:.2f}m, fitness={fitness:.3f}, rmse={rmse:.3f}m)"
            )
            loop_edges.append((prev_id, curr_id, rel_loop_pose))

    submap_cache.clear()
    gc.collect()

    print(
        f"Optimizing pose graph with {len(loop_edges)} verified loop closures"
        f" (filtered from {len(raw_loop_candidates)} candidates)..."
    )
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

    # --- 3D地図の生成と保存 (チャンク分割マージ) ---
    print("Merging and downsampling 3D map in chunks...")
    chunk_size = 200
    chunk_xyz_list = []
    chunk_int_list = []

    for start_idx in range(0, len(keyframes), chunk_size):
        end_idx = min(start_idx + chunk_size, len(keyframes))
        sub_xyz = []
        sub_int = []

        for kf, opt_pose in zip(
            keyframes[start_idx:end_idx], optimized_poses[start_idx:end_idx]
        ):
            xyzi = kf["pts"]
            xyz = xyzi[:, :3]
            intensity = xyzi[:, 3]

            R = opt_pose[:3, :3].astype(np.float32)
            t = opt_pose[:3, 3].astype(np.float32)
            xyz_transformed = (xyz @ R.T) + t

            sub_xyz.append(xyz_transformed)
            sub_int.append(intensity)

        c_xyz, c_int = voxel_downsample_xyzi(
            np.vstack(sub_xyz), np.concatenate(sub_int), voxel_size=0.3
        )
        chunk_xyz_list.append(c_xyz)
        chunk_int_list.append(c_int)
        del sub_xyz, sub_int
        gc.collect()

    ds_xyz, ds_intensity = voxel_downsample_xyzi(
        np.vstack(chunk_xyz_list),
        np.concatenate(chunk_int_list),
        voxel_size=0.3,
    )

    # save_xyzi_ply("map_optimized.ply", ds_xyz, ds_intensity)
    save_xyzi_pcd("map_optimized.pcd", ds_xyz, ds_intensity)
    print(
        f"Saved high-precision 3D maps ({len(ds_xyz)} points, XYZI) to"
        " 'map_optimized.ply' and 'map_optimized.pcd'"
    )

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
        label="Optimized SLAM (Submap + GTSAM)",
    )

    if len(gt_poses) > 0:
        T_align = odom_poses[0] @ np.linalg.inv(gt_poses[0])
        gt_aligned = [T_align @ p for p in gt_poses]
        gt_xy = np.array([p[:2, 3] for p in gt_aligned])
        plt.plot(
            gt_xy[:, 0], gt_xy[:, 1], ":", label="Ground Truth (/kitti/pose)"
        )

    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("KITTI LiDAR SLAM Trajectory (Refined)")
    plt.legend()
    plt.axis("equal")
    plt.grid(True)
    plt.savefig("trajectory.png")
    print("Saved trajectory plot to 'trajectory.png'")


if __name__ == "__main__":
    main()