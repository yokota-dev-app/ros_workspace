# ndt_matching

LiDARスキャンをPCD地図へNDTマッチングし、自己位置、軌跡、地図座標に変換した点群をROS 2で配信します。NDTは地図を`map_pcd`から直接読み込みます。RViz用の地図配信は`points_map_publisher`が担当します。

## ビルド

ROS 2 Humbleの環境をsourceし、pclompサブモジュールを取得してからビルドします。

```bash
git submodule update --init --recursive
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to ndt_matching \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 起動

NDT、地図表示publisher、RVizをまとめて起動する場合:

```bash
ros2 launch ndt_matching ndt_localization.launch.py
```

NDTノードだけを起動する場合:

```bash
ros2 launch ndt_matching ndt_matching.launch.py
```

地図パス、LiDAR topic、初期位置などはlaunch引数で設定できます。例:

```bash
ros2 launch ndt_matching ndt_localization.launch.py \
  pcd_path:=/path/to/map_optimized.pcd \
  lidar_topic:=/velodyne_points \
  initial_x:=0.0 initial_y:=0.0 initial_z:=0.0 initial_yaw:=0.0
```

`ndt_localization.launch.py`は`use_sim_time`がtrueです。bag再生では時計を配信します。

```bash
ros2 bag play /path/to/bag --clock
```

NDTは環境や点密度によって10Hz入力に追いつかないことがあります。その場合、bagを低速再生してください。速度を確認するときは`ndt_search_method:=DIRECT1`を試せますが、既定の`DIRECT7`より収束・精度が変わる場合があります。

## 出力

| Topic | 型 | 用途 |
|---|---|---|
| `/ndt_pose` | `geometry_msgs/msg/PoseStamped` | `map`座標での推定LiDAR姿勢 |
| `/ndt_path` | `nav_msgs/msg/Path` | 推定姿勢履歴 |
| `/ndt_aligned_points` | `sensor_msgs/msg/PointCloud2` | 元スキャンを最終推定姿勢でmap座標へ変換した表示用点群 |
| `map -> ndt_lidar` | TF | 推定姿勢をTFとして配信 |

`/ndt_aligned_points`は表示密度を保つため間引き前の点群を使います。一方、NDT計算には`scan_leaf_size`で間引いた点群を使います。

統合launchのRVizは`map`をFixed Frameとし、地図、aligned cloud、pose、pathを表示します。詳しいアルゴリズム・全パラメータは[仕様書](./SPECIFICATION.md)、技術面接向けのQ&Aは[QA](./QA.md)を参照してください。
