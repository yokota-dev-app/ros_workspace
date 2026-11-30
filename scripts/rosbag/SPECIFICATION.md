# KITTI rosbag2変換アプリ仕様

## 目的と構成

`kitti_odom_all_to_rosbag2.py`はKITTI Odometry raw filesを読み、LiDAR、カラー画像、任意のpose/TFを1つのrosbag2へ逐次シリアライズする単一プロセスのCLIツールです。ROSノードとして実行せず、`rosbag2_py.SequentialWriter`を直接使用します。

## 入力

- `--seq-dir`必須。配下に`velodyne/*.bin`、`times.txt`、`image_2/*.png`または`image_02/*.png`が必要です。
- `.bin`は点ごとにfloat32 `[x,y,z,intensity]`、little-endianを想定します。要素数が4で割り切れない場合はエラーです。
- `times.txt`は各フレームの秒単位相対時刻を1行ずつ記載します。空行は無視し、値をナノ秒へ丸めて基準epochに加算します。
- `--pose-file`は任意。各非空行はKITTI形式3x4行列の12数値です。回転行列と並進を読み込みます。
- LiDAR、画像、時刻件数が一致しない場合、poseを指定してpose件数が時刻件数と一致しない場合は出力開始前に失敗します。
- `--max-frames`は各入力リストを同じ先頭N件に切り詰めます。

## 出力メッセージとトピック

| トピック | 型 | 条件 | 既定header frame |
|---|---|---|---|
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | 常時 | `velodyne` |
| `/camera/image_color` | `sensor_msgs/msg/Image` | 常時 | `camera_color_left` |
| `/kitti/pose` | `geometry_msgs/msg/PoseStamped` | pose file指定時 | `kitti_world` |
| `/tf` | `tf2_msgs/msg/TFMessage` | pose file指定かつ`--no-tf`なし | `kitti_world`→`camera_gray_left` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `base_frame_id != lidar_frame_id`かつ1件以上 | `base_link`→`velodyne` |

各データメッセージのheader stampとbag write timestampは、`base_time_ns + round(times_seconds × 1e9)`です。PointCloud2はheight=1、point_step=16、x/y/z/intensityのfloat32フィールド、BGR画像は`bgr8`で生成します。画像を読み込めない場合は明示的に例外にします。

静的base→LiDAR TFは位置ゼロ・単位回転です。画像カメラ用の外部較正TFは生成しません。pose fileの姿勢は変換行列の値をそのままpose/world-child TFに使用し、カメラからLiDARへの座標変換を適用しません。

## 時刻・frame・変換設計

- 既定基準時刻は`1_700_000_000_000_000_000 ns`です。シミュレーションや他bagとの同期では必要に応じて変更します。
- `--world-frame-id`はpose messageとpose由来TFのparent frameです。
- `--pose-child-frame-id`はpose由来TFのchild frameです。
- `--base-frame-id`と`--lidar-frame-id`が異なるだけでidentity static TFを出力します。実運用に必要なセンサー較正値を推定する処理ではありません。
- frame ID、topic名、storage IDはCLIで変更可能です。storageは`sqlite3`または`mcap`です。実行環境に選択したrosbag2 storage pluginが必要です。

## 実行順序と失敗条件

1. 入力ディレクトリ、画像ディレクトリ、ファイル件数、必要ならpose件数を検証します。
2. 出力URIが既に存在する場合は`FileExistsError`で終了します。
3. SequentialWriterを開き、該当するtopic metadataを登録します。
4. 静的TFがあれば最初のtimestampで1回記録します。
5. フレーム順にLiDAR、画像、任意のposeとTFをシリアライズして書きます。500フレームごと（最終フレームを含む）に進捗を出します。

ファイル不在、件数不一致、無効なpose行（12値以外）、壊れたLiDARバイナリ、画像読込失敗、出力先重複はエラーです。途中I/O障害時のロールバックや部分bagの自動削除は実装されていません。

## KITTI Raw drive変換

`kitti_raw_drive_to_rosbag2.py`はRaw drive配下の`image_02`または`image_03`のカラー画像1系統、`velodyne_points`、`oxts`を読み、`rosbag2_py.SequentialWriter`でrosbag2へ書きます。既定の画像は左カラー画像`image_02`です。

| トピック | 型 | 内容 |
|---|---|---|
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | little-endian float32のx/y/z/intensity |
| `/camera/image_color` | `sensor_msgs/msg/Image` | BGR `bgr8`画像 |
| `/oxts/imu` | `sensor_msgs/msg/Imu` | roll/pitch/yawからの姿勢、wx/wy/wz、ax/ay/az |
| `/oxts/twist` | `geometry_msgs/msg/TwistStamped` | vf/vl/vuをlinear、wf/wl/wuをangularへ格納 |
| `/oxts/navsat_fix` | `sensor_msgs/msg/NavSatFix` | lat/lon/alt |
| `/oxts/raw` | `std_msgs/msg/Float64MultiArray` | OXTSの30数値を`dataformat.txt`順で保持 |

各ストリームはそれぞれの`timestamps.txt`でファイルと対応付けます。KITTIのタイムスタンプはUTCとしてナノ秒精度を保って読み取り、全ストリームを記録時刻でマージしてから書き込みます。`/oxts/raw`の列には数値として記録されたstatus/mode値も含まれます。`NavSatFix`のstatusはGPS fix、測位精度共分散はunknownとして設定します。

この変換は画像とLiDARを時間的に同期するもので、画像への追加色変換・幾何補正やセンサー間の外部較正TF生成は行いません。`--max-messages`はセンサーレコード数を制限し、OXTS 1レコードはIMU、Twist、NavSatFix、rawの4件としてbagに書かれます。