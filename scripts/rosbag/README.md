# rosbag変換アプリ

`kitti_odom_all_to_rosbag2.py`はKITTI OdometryデータセットのLiDAR、カラー画像、任意の姿勢ファイルをまとめてROS 2 rosbag2に変換します。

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
