# ndt_matching

The NDT implementation uses the OpenMP-enabled `pclomp` library, included as a
workspace submodule. Initialize it after cloning:

```bash
git submodule update --init --recursive
```

Build `pclomp` and its dependent node in order:

```bash
colcon build --base-paths src --packages-up-to ndt_matching \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

The launch files default to the stable `DIRECT7` search method and eight
OpenMP threads. To try the faster, less stable `DIRECT1` method:

```bash
ros2 launch ndt_matching ndt_matching.launch.py ndt_search_method:=DIRECT1
```

Use `ndt_num_threads:=N` to change the number of OpenMP threads.
# points_map_publisher

PCD点群地図を起動時に読み込み、ROS 2の`PointCloud2`として一度だけ配信するC++ノードです。NDTマッチング用の地図読み込みとは独立しており、主にRViz表示に使います。

## ビルド

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to points_map_publisher \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 起動

```bash
ros2 launch points_map_publisher points_map_publisher.launch.py
```

PCD、frame、topicはlaunch引数で変更できます。

```bash
ros2 launch points_map_publisher points_map_publisher.launch.py \
  pcd_path:=/path/to/map_optimized.pcd frame_id:=map topic:=/points_map
```

既定PCDはワークスペースの`map_optimized.pcd`を指しています。別環境では`pcd_path`を実在するPCDの絶対パスに置き換えてください。

## 配信仕様

- 既定topic: `/points_map` (`sensor_msgs/msg/PointCloud2`)
- 既定frame: `map`
- PCDはPointXYZI形式でロードされ、追加の間引き・座標変換は行いません。
- メッセージはノード起動時に1回publishします。Reliable + Transient Local、depth 1のQoSにより、publisherが稼働中なら後から接続したcompatible subscriberにも保持中の地図が届きます。
- RVizではFixed Frameを`map`に設定し、PointCloud2 displayのtopicを`/points_map`にします。

入力PCDが読めない場合はノードがエラー終了します。面接向けQ&Aは[QA](./QA.md)、詳細な動作と制約は[仕様書](./SPECIFICATION.md)を参照してください。
