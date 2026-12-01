# traversability_detection

LiDAR `PointCloud2`の各点をXY平面のグリッドに分け、セル内の高さ幅から走行可能領域、障害物、unknownを判定するROS 2ノードです。走行可能点を緑、障害物点を赤、判定困難な点をグレーの`PointCloud2`として出力します。

## ビルド

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select traversability_detection \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 起動とRViz表示

```bash
ros2 launch traversability_detection traversability_detection.launch.py
```

入力topicを変える例:

```bash
ros2 launch traversability_detection traversability_detection.launch.py \
  input_topic:=/velodyne_points \
  grid_size:=0.5 \
  obstacle_height_threshold:=0.25
```

LaunchはノードとRVizを起動します。入力点群の`frame_id`をRViz Fixed Frameとして使います。

## Topics

| Topic | 型 | 用途 |
|---|---|---|
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | 入力点群 |
| `/traversability/drivable_points` | `sensor_msgs/msg/PointCloud2` | 走行可能点（緑） |
| `/traversability/obstacle_points` | `sensor_msgs/msg/PointCloud2` | 走行不可点（赤） |
| `/traversability/unknown_points` | `sensor_msgs/msg/PointCloud2` | 点数不足または地面推定失敗で判定困難な点（グレー） |

## Parameters

| Parameter | Default | Description |
|---|---:|---|
| `input_topic` | `/velodyne_points` | 入力PointCloud2 |
| `drivable_topic` | `/traversability/drivable_points` | 走行可能点の出力 |
| `obstacle_topic` | `/traversability/obstacle_points` | 障害物点の出力 |
| `unknown_topic` | `/traversability/unknown_points` | 判定困難な点の出力 |
| `grid_size` | `0.5` m | XYグリッドの一辺 |
| `obstacle_height_threshold` | `0.25` m | セルの高さ幅の障害物しきい値 |
| `min_points_per_cell` | `5` | これ未満のセルをunknown扱いする最小点数 |
| `use_ground_ransac` | `true` | 地面平面をRANSAC推定して高さ基準にする |
| `ground_distance_threshold` | `0.15` m | RANSACの平面インライア距離 |
| `ground_angle_tolerance` | `20.0` deg | 水平面法線（LiDAR +Z）からの角度許容値 |
| `ransac_max_iterations` | `100` | 平面RANSAC反復上限 |
| `ransac_min_inliers` | `50` | 地面平面を採用する最小インライア数 |

RANSAC有効時は各点の平面符号付き距離を高さとして扱い、地面平面を高さ0の基準に含めます。点数が`min_points_per_cell`未満のセルは高さにかかわらずunknownにします。十分な点があり、セルの高さ幅がしきい値以上ならセル内の全点を障害物に分類します。RANSAC有効時に十分な地面インライアを得られないスキャンもunknownとして出力し、警告します。RANSAC無効時はLiDAR座標のz範囲を使います。

この方式は幾何的な高さ変化に基づく簡易分類で、路面の意味理解や車両の幅・進行方向を考慮した安全保証ではありません。設置環境に合わせてグリッド幅、しきい値、RANSAC条件を調整してください。
