# ndt_matching 仕様・システム設計

## 1. 目的と構成

ROS 2 HumbleのC++ノード`ndt_matching_node`が、入力LiDARスキャンをPCD地図へNDT登録し、姿勢と可視化データをpublishします。実装は`pclomp::NormalDistributionsTransform<PointXYZI, PointXYZI>`を使い、地図をファイルから直接ロードします。

関連プロセス:

- `points_map_publisher`: RViz用に同じPCDを`/points_map`で配信。NDTはこのtopicを購読しません。
- `rviz2`: 統合launchから起動し、地図・姿勢・経路・aligned cloudを表示します。
- `pclomp`: ワークスペースsubmoduleとしてOpenMP NDTを提供します。

## 2. 入力・出力インターフェース

### 入力

| 項目 | 型/既定値 | 説明 |
|---|---|---|
| `map_pcd` | file path | NDTノードが直接ロードするPointXYZI PCD |
| `lidar_topic` | `/velodyne_points` | 入力PointCloud2 |
| `map_frame` | `map` | pose、TF、aligned cloudのframe |
| `initial_x/y/z` | `0.0` | map座標での初期位置[m] |
| `initial_roll/pitch/yaw` | `0.0` | 初期姿勢[rad] |
| `pose_topic` | `/ndt_pose` | 推定PoseStampedの配信先 |
| `path_topic` | `/ndt_path` | 推定Pathの配信先 |
| `aligned_points_topic` | `/ndt_aligned_points` | map座標点群の配信先 |

入力PointCloud2はPCL PointXYZIへ変換し、有限XYZ点のみ残します。intensityはNDT幾何登録では使わず、PointXYZI型との入出力互換用です。

### 出力

| 項目 | 型 | 内容 |
|---|---|---|
| `/ndt_pose` | `PoseStamped` | map座標の推定LiDAR姿勢。入力stampを使用 |
| `/ndt_path` | `Path` | 成功した推定姿勢の履歴。最大5000 pose |
| `/ndt_aligned_points` | `PointCloud2` | 有限化した入力の全解像度点群を最終変換でmap座標へ変換。配信時刻をstampに使用 |
| TF `map -> ndt_lidar` | `TransformStamped` | 推定位置・姿勢 |

aligned cloud用PublisherはSensorDataQoSです。RVizはこのtopicを表示し、NDT処理用のダウンサンプル結果は表示に使いません。

## 3. 処理パイプライン

1. **初期化:** PCDをPCLでロードし、有限XYZ点を抽出します。
2. **ターゲット簡略化:** `map_leaf_size`のVoxelGridで地図を間引きます。既定は1mです。
3. **局所ターゲット生成:** 初期位置を中心に、一辺`map_crop_size`(既定200m)の立方体で地図を切り出し、pclomp NDTターゲットにします。空の切り出しは明示的エラーです。
4. **スキャン前処理:** ROS PointCloud2をPCLへ変換し、有限XYZ点を抽出します。NDTソース用に`scan_leaf_size`のVoxelGridを実行します。
5. **初期変換:** 初回は初期位置・姿勢を利用します。過去2回の成功推定があり時刻が単調なら、直近の2姿勢の差をstamp間隔でスケールし、最大3倍まで位置・回転を外挿します。予測区間が1秒を超える場合は外挿しません。
6. **局所地図更新:** 予測位置と局所地図中心の距離が`map_crop_size/4`を超えたら、その予測位置を中心に切り出し直します。
7. **NDT:** `setInputSource`後、予測変換を初期値として`align`します。収束しなかった場合はpose/path/aligned cloudをpublishせず、throttled warningを記録します。
8. **出力:** 成功時の最終変換を姿勢、TF、Pathに反映します。元スキャンへ同じ変換を適用した全解像度点群を`/ndt_aligned_points`へpublishします。

購読キューはSensorDataQoS、depth 1です。計算が入力周期に追いつかないと古いscanが破棄され最新scanを処理します。CPU負荷によりリアルタイム性が保証されるものではありません。

## 4. NDT設定と既定値

C++ノード既定値:

| Parameter | 既定値 | 説明 |
|---|---:|---|
| `map_leaf_size` | 1.0m | PCD地図のダウンサンプリング幅 |
| `map_crop_size` | 200.0m | 局所地図の立方体一辺 |
| `scan_leaf_size` | 2.0m | NDT入力スキャンのボクセル幅 |
| `ndt_resolution` | 2.0m | NDT covariance voxel resolution |
| `max_iterations` | 10 | NDT最大反復数 |
| `transformation_epsilon` | 0.01 | 変換収束しきい値 |
| `step_size` | 1.0 | Newton line search最大step |
| `ndt_num_threads` | 8 | OpenMPスレッド数 |
| `ndt_search_method` | `DIRECT7` | `KDTREE`, `DIRECT26`, `DIRECT7`, `DIRECT1` |
| `max_path_poses` | 5000 | Path履歴上限 |
| `use_sim_time` | ROS既定 | Launchから時刻sourceを切り替える標準parameter |

両launchはC++既定値を一部上書きします。`ndt_matching.launch.py`ではscan leaf 2.0m、最大反復10。`ndt_localization.launch.py`ではscan leaf 0.5m、最大反復5です。ほかの共通NDT値は上表の値です。`map_leaf_size`は`ndt_resolution`より小さくなければ起動時に拒否します。

## 5. Launchと運用

- `ndt_matching.launch.py`: NDTノード単体。
- `ndt_localization.launch.py`: 地図publisher、NDT、RVizをまとめて起動。地図パラメータ名は`pcd_path`。
- 統合launchは`use_sim_time=true`。bag再生では`ros2 bag play <bag> --clock`を使います。
- よく使う引数: `initial_x/y/z`, `initial_roll/pitch/yaw`, `scan_leaf_size`, `map_leaf_size`, `map_crop_size`, `ndt_resolution`, `max_iterations`, `ndt_num_threads`, `ndt_search_method`。
- `DIRECT1`は速い場合がありますが、結果が不安定になることがあります。推定品質を比較せず本番値として採用しないでください。

## 6. 失敗条件と制約

- 空の`map_pcd`、PCDロード失敗、有限な地図点なし、パラメータの非有限・非正値、NDT resolution以下のmap leaf、未知のsearch methodは起動時エラーです。
- 初期値はユーザーが設定する必要があり、初期位置が地図の誤った場所にあると局所最適へ収束する可能性があります。
- `/ndt_pose`はbase_linkではなく、入力LiDAR frameの姿勢です。base frameを使う場合は外部較正TFが別途必要です。
- `hasConverged()`のみでマッチング品質を受理しており、確率や移動量の異常値を棄却する品質ゲートはありません。
- full-resolution aligned cloudは1スキャンあたりの通信量・RViz描画負荷が大きくなります。