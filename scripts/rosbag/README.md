# rosbag変換アプリ

`kitti_odom_all_to_rosbag2.py`はKITTI OdometryデータセットのLiDAR、カラー画像、任意の姿勢ファイルをまとめてROS 2 rosbag2に変換します。

`kitti_raw_drive_to_rosbag2.py`はKITTI Rawの1 driveからカラー画像1系統、OXTS、Velodyne点群をROS 2 rosbag2に変換します。

## 必要環境

ROS 2 HumbleのPython環境と、`rosbag2_py`、ROSメッセージ型、NumPy、OpenCVが必要です。実行前にROS環境をsourceしてください。

## 入力データ構成

`--seq-dir`は、次のファイルを含むシーケンスディレクトリを指定します。

```text
sequence/
  times.txt
  velodyne/*.bin
  image_2/*.png       # または image_02/*.png
```

各`.bin`はfloat32の`x, y, z, intensity`が連続するKITTI形式です。`times.txt`の行数、画像数、LiDAR数は一致している必要があります。姿勢ファイルはオプションで、1行に3x4変換行列の12数値を記載します。

## 変換例

```bash
source /opt/ros/humble/setup.bash
python3 scripts/rosbag/kitti_odom_all_to_rosbag2.py \
  --seq-dir /data/KITTI/sequences/00 \
  --pose-file /data/KITTI/poses/00.txt \
  --out /data/bags/kitti_00 \
  --storage mcap
```

姿勢を付けずに変換する場合は`--pose-file`を省略します。動作確認用に先頭100フレームだけ変換する場合:

```bash
python3 scripts/rosbag/kitti_odom_all_to_rosbag2.py \
  --seq-dir /data/KITTI/sequences/00 \
  --out /data/bags/kitti_00_100 \
  --max-frames 100
```

出力パスが既に存在する場合は上書きせずエラーにします。

## 主なオプション

| オプション | 既定値 | 説明 |
|---|---|---|
| `--seq-dir` | 必須 | KITTI sequence directory |
| `--pose-file` | なし | 12値/行のKITTI姿勢テキスト |
| `--out` | 必須 | rosbag2出力ディレクトリ |
| `--storage` | `sqlite3` | `sqlite3`または`mcap` |
| `--lidar-topic` | `/velodyne_points` | LiDAR PointCloud2 topic |
| `--image-topic` | `/camera/image_color` | カラー画像topic |
| `--pose-topic` | `/kitti/pose` | PoseStamped topic |
| `--no-tf` | 無効 | pose由来の`/tf`出力を抑止 |
| `--base-time-ns` | `1700000000000000000` | KITTI相対時刻の基準epoch[ns] |
| `--max-frames` | 全件 | 先頭から変換するフレーム数 |

ほかにLiDAR、base、camera、world、pose-childの各frame IDを指定するオプションがあります。既定では`base_link`、`velodyne`、`camera_color_left`、`kitti_world`、`camera_gray_left`です。

生成bagの内容は以下で確認できます。

```bash
ros2 bag info /data/bags/kitti_00
```

## KITTI Raw driveの変換

```bash
source /opt/ros/humble/setup.bash
python3 scripts/rosbag/kitti_raw_drive_to_rosbag2.py \
  --drive-dir /data/KITTI/2011_10_03/2011_10_03_drive_0027_sync \
  --out /data/bags/kitti_2011_10_03_drive_0027 \
  --storage mcap
```

既定では左カラー画像の`image_02`を使います。右カラー画像を使う場合は`--image-camera image_03`を指定します。出力先は既存ディレクトリと重複できません。

| トピック | 型 | 内容 |
|---|---|---|
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | XYZI点群 |
| `/camera/image_color` | `sensor_msgs/msg/Image` | 選択したカラー画像（`bgr8`） |
| `/oxts/imu` | `sensor_msgs/msg/Imu` | 姿勢、車体軸角速度、車体軸加速度 |
| `/oxts/twist` | `geometry_msgs/msg/TwistStamped` | `vf/vl/vu`速度と`wf/wl/wu`角速度 |
| `/oxts/navsat_fix` | `sensor_msgs/msg/NavSatFix` | 緯度、経度、高度 |
| `/oxts/raw` | `std_msgs/msg/Float64MultiArray` | OXTS 30列すべて。列順は`dataformat.txt`の順 |

センサーごとに異なるKITTIのタイムスタンプをUTC時刻として読み、各メッセージheaderとbag記録時刻に設定して時系列順に書き込みます。先頭の少量で試す場合は`--max-messages 20`を指定できます（OXTSレコード1件は4トピックに記録されます）。
