import gc
import multiprocessing as mp
import os
from dataclasses import dataclass
from pathlib import Path

from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class SlamConfig:
    bag_path: Path = Path("kitti_00_all_bag/")
    keyframe_distance_threshold: float = 0.5
    scan_context_exclude_recent: int = 30
    scan_context_top_k: int = 5
    scan_context_distance_threshold: float = 0.35
    max_loop_odom_distance: float = 40.0
    submap_window: int = 5
    loop_neighbor_window: int = 3
    map_chunk_size: int = 200
    ground_map_chunk_size: int = 50
    map_voxel_size: float = 0.3
    ground_map_voxel_size: float = 0.05


@dataclass
class Keyframe:
    id: int
    frame: int
    pose: np.ndarray
    pts: np.ndarray
    ground_pts: np.ndarray


@dataclass
class LoopCandidate:
    previous_id: int
    current_id: int
    relative_pose: np.ndarray
    scan_context_distance: float
    fitness: float
    rmse: float


OdomEdge = tuple[int, int, np.ndarray]


# ==========================================
# 1. 軽量バイナリPCD書き出し & ボクセル間引き
# ==========================================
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
# 2. Scan Context (大域的ループ検出記述子)
# ==========================================
class ScanContextManager:
    """
    3D点群から極座標グリッド記述子(Scan Context)とRing Keyを生成し、
    オドメトリのドリフトが大きくても大域的なループ候補と初期Yaw角を高速検出する。
    """

    def __init__(
        self,
        num_rings: int = 20,
        num_sectors: int = 60,
        max_radius: float = 80.0,
        lidar_height: float = 1.73,
    ):
        self.num_rings = num_rings
        self.num_sectors = num_sectors
        self.max_radius = max_radius
        self.lidar_height = lidar_height
        self.descriptors = []  # list of (num_rings, num_sectors)
        self.ring_keys = []    # list of (num_rings,)

    def make_descriptor(self, pts: np.ndarray) -> np.ndarray:
        xyz = pts[:, :3]
        r = np.hypot(xyz[:, 0], xyz[:, 1])
        valid = (r > 1.0) & (r < self.max_radius)
        xyz = xyz[valid]
        r = r[valid]

        if len(xyz) == 0:
            return np.zeros((self.num_rings, self.num_sectors), dtype=np.float32)

        # 地面基準の高さにシフト (KITTI Velodyne高さは約1.73m)
        z = xyz[:, 2] + self.lidar_height
        theta = np.arctan2(xyz[:, 1], xyz[:, 0]) + np.pi  # [0, 2*pi]

        ring_idx = np.clip(
            (r / self.max_radius * self.num_rings).astype(np.int32),
            0,
            self.num_rings - 1,
        )
        sector_idx = np.clip(
            (theta / (2.0 * np.pi) * self.num_sectors).astype(np.int32),
            0,
            self.num_sectors - 1,
        )

        # 各セルの最大高さを高速集計
        sc = np.zeros((self.num_rings, self.num_sectors), dtype=np.float32)
        np.maximum.at(sc, (ring_idx, sector_idx), np.maximum(z, 0.0))
        return sc

    def add_keyframe(self, pts: np.ndarray):
        sc = self.make_descriptor(pts)
        # Ring Key: 各リングの非ゼロセル割合（回転不変な1次元特徴ベクトル）
        ring_key = np.count_nonzero(sc, axis=1).astype(np.float32) / self.num_sectors
        self.descriptors.append(sc)
        self.ring_keys.append(ring_key)

    @staticmethod
    def _sc_distance(sc1: np.ndarray, sc2: np.ndarray):
        """列方向のコサイン距離による類似度評価（高速列シフト探索）"""
        num_sectors = sc1.shape[1]
        norm1 = np.linalg.norm(sc1, axis=0) + 1e-6
        norm2 = np.linalg.norm(sc2, axis=0) + 1e-6
        sc1_n = sc1 / norm1
        sc2_n = sc2 / norm2

        # まずセクターごとの総和ベクトルで最適なYawシフト量を高速推定
        sig1 = np.sum(sc1_n, axis=0)
        sig2 = np.sum(sc2_n, axis=0)
        best_shift = 0
        best_corr = -1e9
        for shift in range(num_sectors):
            corr = np.dot(sig1, np.roll(sig2, shift))
            if corr > best_corr:
                best_corr = corr
                best_shift = shift

        # 推定シフト周辺 (±2セクター) で厳密なコサイン距離を計算
        min_dist = 1.0
        final_shift = best_shift
        for offset in range(-2, 3):
            s = (best_shift + offset) % num_sectors
            sc2_shifted = np.roll(sc2_n, s, axis=1)
            valid_cols = (norm1 > 1e-3) & (np.roll(norm2, s) > 1e-3)
            if not np.any(valid_cols):
                continue
            cos_sim = np.sum(
                sc1_n[:, valid_cols] * sc2_shifted[:, valid_cols], axis=0
            )
            dist = 1.0 - float(np.mean(cos_sim))
            if dist < min_dist:
                min_dist = dist
                final_shift = s

        yaw_diff_rad = final_shift * (2.0 * np.pi / num_sectors)
        if yaw_diff_rad > np.pi:
            yaw_diff_rad -= 2.0 * np.pi
        return min_dist, yaw_diff_rad

    def detect_loop(
        self,
        curr_idx: int,
        exclude_recent: int = 30,
        top_k: int = 5,
        sc_dist_thresh: float = 0.35,
    ):
        """
        curr_idx の Scan Context に最も類似する過去キーフレームを大域探索する。
        戻り値: (matched_prev_id, sc_dist, init_yaw_rad) または None
        """
        if curr_idx <= exclude_recent:
            return None

        curr_rk = self.ring_keys[curr_idx]
        curr_sc = self.descriptors[curr_idx]

        # 1. Ring Key のL2距離で上位 top_k 候補に高速絞り込み
        cand_rks = np.array(self.ring_keys[: curr_idx - exclude_recent])
        rk_dists = np.linalg.norm(cand_rks - curr_rk, axis=1)
        top_indices = np.argsort(rk_dists)[:top_k]

        # 2. Scan Context 厳密比較でベストマッチと初期Yaw角を決定
        best_id = None
        best_dist = sc_dist_thresh
        best_yaw = 0.0

        for cand_id in top_indices:
            dist, yaw_rad = self._sc_distance(curr_sc, self.descriptors[cand_id])
            if dist < best_dist:
                best_dist = dist
                best_id = int(cand_id)
                best_yaw = yaw_rad

        if best_id is not None:
            return best_id, best_dist, best_yaw
        return None


# ==========================================
# 3. MCAPファイルからのデータ読み込み関数
# ==========================================
def load_kitti_mcap(bag_dir: str):
    clouds = []
    gt_poses = []

    print(f"Loading MCAP from: {bag_dir} ...")
    with AnyReader([Path(bag_dir)]) as reader:
        vel_conns = [
            c for c in reader.connections if c.topic == "/velodyne_points"
        ]
        for conn, _, rawdata in reader.messages(connections=vel_conns):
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
        for conn, _, rawdata in reader.messages(connections=pose_conns):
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
# 4. サブマップ構築 & 2段階精密ICP (Scan Context初期Yaw対応)
# ==========================================
def build_local_submap(
    keyframes: list[Keyframe], center_idx: int, window: int = 5
) -> np.ndarray:
    center_pose_inv = np.linalg.inv(keyframes[center_idx].pose)
    start_idx = max(0, center_idx - window)
    end_idx = min(len(keyframes), center_idx + window + 1)

    sub_points = []
    for idx in range(start_idx, end_idx):
        rel_T = center_pose_inv @ keyframes[idx].pose
        pts = keyframes[idx].pts[:, :3].astype(np.float64)
        pts_tf = (pts @ rel_T[:3, :3].T) + rel_T[:3, 3]
        sub_points.append(pts_tf)

    return np.vstack(sub_points)


def compute_submap_loop_icp(
    source_pts,
    target_submap_pts,
    init_rel_pose,
    voxel_size=0.4,
):
    """
    Scan Context から得た初期相対姿勢 (init_rel_pose) を起点に、
    2段階 Point-to-Plane ICP で精密な相対変換を計算する。
    """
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

    # 第1段階: 粗い探索距離 (2.5m) で大域的な位置ズレを吸収
    reg_coarse = o3d.pipelines.registration.registration_icp(
        src_pcd,
        tgt_pcd,
        max_correspondence_distance=2.5,
        init=init_rel_pose,
        estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        criteria=o3d.pipelines.registration.ICPConvergenceCriteria(
            max_iteration=40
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

    # 厳格な採用基準 (重なり率 >= 0.78, RMSE <= 0.32m)
    is_valid = reg_fine.fitness >= 0.78 and reg_fine.inlier_rmse <= 0.32
    if is_valid:
        return (
            True,
            reg_fine.transformation,
            reg_fine.fitness,
            reg_fine.inlier_rmse,
        )
    return False, None, reg_fine.fitness, reg_fine.inlier_rmse


# ==========================================
# 5. GTSAM専用ワーカープロセス
# ==========================================
def _gtsam_worker(
    keyframes_poses: list[np.ndarray],
    odom_edges: list[OdomEdge],
    loop_edges: list[OdomEdge],
    out_npy_path: str,
) -> None:
    import gtsam

    graph = gtsam.NonlinearFactorGraph()
    initial_estimate = gtsam.Values()

    odom_noise = gtsam.noiseModel.Diagonal.Sigmas(
        np.array([0.01, 0.01, 0.01, 0.03, 0.03, 0.03])
    )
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
# 6. SLAMパイプライン
# ==========================================
def run_odometry_and_build_keyframes(
    clouds: list[np.ndarray], pipeline_config: SlamConfig
) -> tuple[list[np.ndarray], list[Keyframe], ScanContextManager]:
    kiss_config = load_config(None)
    kiss_config.data.max_range = 100.0
    kiss_config.data.min_range = 2.0
    kiss_config.data.deskew = False
    kiss_config.mapping.voxel_size = 1.0
    odometry = KissICP(config=kiss_config)

    sc_manager = ScanContextManager(
        num_rings=20, num_sectors=60, max_radius=80.0, lidar_height=1.73
    )

    odom_poses: list[np.ndarray] = []
    keyframes: list[Keyframe] = []

    print("Running KISS-ICP Odometry & Building Scan Context...")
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
            last_kf_pose = keyframes[-1].pose
            dist = np.linalg.norm(curr_pose[:3, 3] - last_kf_pose[:3, 3])
            if dist >= pipeline_config.keyframe_distance_threshold:
                is_kf = True

        if is_kf:
            # Scan Context は元の高密度スキャンから記述子を生成
            sc_manager.add_keyframe(xyzi)

            # 1. 全体地図用 (0.2m)
            ds_xyz, ds_int = voxel_downsample_xyzi(
                xyzi[:, :3], xyzi[:, 3], voxel_size=0.2
            )
            ds_xyzi = np.hstack([ds_xyz, ds_int[:, None]])

            # 2. 路面付近点群用 (KITTI Velodyne高さは約1.73mなので、z=-1.73m前後を抽出して1cm間引き)
            velodyne_height = 1.73
            ground_offset = 0.3  # 地面からのオフセット
            ground_mask = (xyzi[:, 2] >= -velodyne_height - ground_offset) & (
                xyzi[:, 2] <= -velodyne_height + ground_offset
            )
            g_raw = xyzi[ground_mask]
            g_xyz, g_int = voxel_downsample_xyzi(
                g_raw[:, :3], g_raw[:, 3], voxel_size=0.01
            )
            g_xyzi = np.hstack([g_xyz, g_int[:, None]])

            keyframes.append(
                Keyframe(
                    id=len(keyframes),
                    frame=i,
                    pose=curr_pose,
                    pts=ds_xyzi,
                    ground_pts=g_xyzi,
                )
            )

    print(f"Extracted {len(keyframes)} keyframes with Scan Context descriptors.")
    return odom_poses, keyframes, sc_manager


def detect_loop_candidates(
    keyframes: list[Keyframe],
    scan_context: ScanContextManager,
    config: SlamConfig,
) -> tuple[list[OdomEdge], list[LoopCandidate]]:
    odom_edges: list[OdomEdge] = []
    loop_candidates: list[LoopCandidate] = []
    submap_cache = {}

    for kf in keyframes:
        kf_id = kf.id
        pose = kf.pose

        if kf_id > 0:
            prev_pose = keyframes[kf_id - 1].pose
            rel_pose = np.linalg.inv(prev_pose) @ pose
            odom_edges.append((kf_id - 1, kf_id, rel_pose))

        # 距離制限なしで Scan Context により大域的にループ候補を検索
        sc_match = scan_context.detect_loop(
            curr_idx=kf_id,
            exclude_recent=config.scan_context_exclude_recent,
            top_k=config.scan_context_top_k,
            sc_dist_thresh=config.scan_context_distance_threshold,
        )

        if sc_match is not None:
            prev_id, sc_dist, init_yaw = sc_match
            prev_pose = keyframes[prev_id].pose

            # あまりにも遠すぎる誤マッチ(例: 40m以上の累積ドリフト超過)のみ安全フィルタで除外
            odom_dist = np.linalg.norm(pose[:3, 3] - prev_pose[:3, 3])
            if odom_dist > config.max_loop_odom_distance:
                continue

            if prev_id not in submap_cache:
                submap_cache[prev_id] = build_local_submap(
                    keyframes, prev_id, window=config.submap_window
                )

            # Scan Context が推定した初期Yaw回転角を反映した初期相対姿勢を構築
            # (同じ場所に戻った前提なので並進初期値は0、回転は推定Yaw角を使用)
            init_rel_pose = np.eye(4)
            init_rel_pose[:3, :3] = Rotation.from_euler(
                "z", -init_yaw
            ).as_matrix()

            success, rel_loop_pose, fitness, rmse = compute_submap_loop_icp(
                kf.pts, submap_cache[prev_id], init_rel_pose
            )
            if success:
                loop_candidates.append(
                    LoopCandidate(
                        previous_id=prev_id,
                        current_id=kf_id,
                        relative_pose=rel_loop_pose,
                        scan_context_distance=sc_dist,
                        fitness=fitness,
                        rmse=rmse,
                    )
                )

    submap_cache.clear()
    gc.collect()
    return odom_edges, loop_candidates


def filter_consistent_loop_candidates(
    candidates: list[LoopCandidate], neighbor_window: int
) -> list[LoopCandidate]:
    # 時間的連続性フィルタ: 指定幅以内にループ検出があるペアのみ確定
    verified_candidates = []
    valid_curr_ids = {candidate.current_id for candidate in candidates}
    for candidate in candidates:
        has_neighbor = any(
            candidate.current_id + offset in valid_curr_ids
            for offset in range(-neighbor_window, neighbor_window + 1)
            if offset != 0
        )
        if has_neighbor:
            print(
                f"SC Loop Verified: KF {candidate.current_id} <-> "
                f"{candidate.previous_id} "
                f"(sc_dist={candidate.scan_context_distance:.3f}, "
                f"fitness={candidate.fitness:.3f}, rmse={candidate.rmse:.3f}m)"
            )
            verified_candidates.append(candidate)
    return verified_candidates


def optimize_pose_graph(
    keyframes: list[Keyframe],
    odom_edges: list[OdomEdge],
    loop_candidates: list[LoopCandidate],
    raw_candidate_count: int,
) -> list[np.ndarray]:
    keyframes_poses = [keyframe.pose for keyframe in keyframes]
    loop_edges = [
        (candidate.previous_id, candidate.current_id, candidate.relative_pose)
        for candidate in loop_candidates
    ]
    print(
        f"Optimizing pose graph with {len(loop_edges)} verified Scan Context"
        f" loop closures (from {raw_candidate_count} candidates)..."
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
    return optimized_poses


def merge_keyframe_map(
    point_clouds: list[np.ndarray],
    optimized_poses: list[np.ndarray],
    chunk_size: int,
    voxel_size: float,
) -> tuple[np.ndarray, np.ndarray]:
    chunk_xyz_list = []
    chunk_intensity_list = []

    for start_idx in range(0, len(point_clouds), chunk_size):
        end_idx = min(start_idx + chunk_size, len(point_clouds))
        chunk_xyz = []
        chunk_intensity = []
        for xyzi, opt_pose in zip(
            point_clouds[start_idx:end_idx], optimized_poses[start_idx:end_idx]
        ):
            if len(xyzi) == 0:
                continue
            xyz = xyzi[:, :3]
            intensity = xyzi[:, 3]

            R = opt_pose[:3, :3].astype(np.float32)
            t = opt_pose[:3, 3].astype(np.float32)
            xyz_transformed = (xyz @ R.T) + t

            chunk_xyz.append(xyz_transformed)
            chunk_intensity.append(intensity)

        if chunk_xyz:
            downsampled_xyz, downsampled_intensity = voxel_downsample_xyzi(
                np.vstack(chunk_xyz),
                np.concatenate(chunk_intensity),
                voxel_size=voxel_size,
            )
            chunk_xyz_list.append(downsampled_xyz)
            chunk_intensity_list.append(downsampled_intensity)
        del chunk_xyz, chunk_intensity
        gc.collect()

    if not chunk_xyz_list:
        return np.empty((0, 3), dtype=np.float32), np.empty(0, dtype=np.float32)

    return voxel_downsample_xyzi(
        np.vstack(chunk_xyz_list),
        np.concatenate(chunk_intensity_list),
        voxel_size=voxel_size,
    )


def save_optimized_maps(
    keyframes: list[Keyframe],
    optimized_poses: list[np.ndarray],
    config: SlamConfig,
) -> None:
    print("Merging and downsampling 3D map in chunks...")
    map_xyz, map_intensity = merge_keyframe_map(
        [keyframe.pts for keyframe in keyframes],
        optimized_poses,
        chunk_size=config.map_chunk_size,
        voxel_size=config.map_voxel_size,
    )
    if len(map_xyz) == 0:
        raise ValueError("Cannot save the optimized map: no points were available.")
    save_xyzi_pcd("map_optimized.pcd", map_xyz, map_intensity)
    print(
        f"Saved high-precision 3D maps ({len(map_xyz)} points, XYZI) "
    )

    # --- 路面付近 3D地図の生成と保存 (分解能 1cm) ---
    print("Merging and downsampling 1cm ground point cloud map...")
    ground_xyz, ground_intensity = merge_keyframe_map(
        [keyframe.ground_pts for keyframe in keyframes],
        optimized_poses,
        chunk_size=config.ground_map_chunk_size,
        voxel_size=config.ground_map_voxel_size,
    )
    if len(ground_xyz) > 0:
        save_xyzi_pcd("ground_points.pcd", ground_xyz, ground_intensity)
        print(
            f"Saved 1cm ground 3D map ({len(ground_xyz)} points, XYZI) to 'ground_points.pcd'"
        )


def plot_trajectories(
    odom_poses: list[np.ndarray],
    optimized_poses: list[np.ndarray],
    gt_poses: list[np.ndarray],
) -> None:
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
        label="Optimized SLAM (Scan Context + GTSAM)",
    )

    if len(gt_poses) > 0:
        # KITTI Camera (X: right, Y: down, Z: forward) -> ROS/Velodyne (X: forward, Y: left, Z: up)
        T_cam_to_ros = np.array([
            [0.0,  0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -1.0, 0.0, 0.0],
            [0.0,  0.0, 0.0, 1.0],
        ], dtype=np.float64)
        T_ros_to_cam = np.linalg.inv(T_cam_to_ros)
        gt_poses_ros = [T_cam_to_ros @ p @ T_ros_to_cam for p in gt_poses]

        T_align = odom_poses[0] @ np.linalg.inv(gt_poses_ros[0])
        gt_aligned = [T_align @ p for p in gt_poses_ros]
        gt_xy = np.array([p[:2, 3] for p in gt_aligned])
        plt.plot(
            gt_xy[:, 0], gt_xy[:, 1], ":", label="Ground Truth (/kitti/pose)"
        )

    plt.xlabel("X [m]")
    plt.ylabel("Y [m]")
    plt.title("KITTI LiDAR SLAM Trajectory (Scan Context)")
    plt.legend()
    plt.axis("equal")
    plt.grid(True)
    plt.savefig("trajectory.png")
    print("Saved trajectory plot to 'trajectory.png'")


def main() -> None:
    config = SlamConfig()
    clouds, gt_poses = load_kitti_mcap(str(config.bag_path))

    odom_poses, keyframes, scan_context = run_odometry_and_build_keyframes(
        clouds, config
    )
    del clouds
    gc.collect()

    odom_edges, loop_candidates = detect_loop_candidates(
        keyframes, scan_context, config
    )
    verified_candidates = filter_consistent_loop_candidates(
        loop_candidates, config.loop_neighbor_window
    )
    optimized_poses = optimize_pose_graph(
        keyframes,
        odom_edges,
        verified_candidates,
        raw_candidate_count=len(loop_candidates),
    )
    save_optimized_maps(keyframes, optimized_poses, config)
    plot_trajectories(odom_poses, optimized_poses, gt_poses)


if __name__ == "__main__":
    main()