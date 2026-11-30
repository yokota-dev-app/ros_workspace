# points_map_publisher 仕様・システム設計

## 1. 概要

`points_map_publisher_node`は、PointXYZI PCDを起動時に読み込んでROS 2 `sensor_msgs/msg/PointCloud2`へ変換し、地図topicへ一度配信します。ノードはC++、rclcpp、PCL、pcl_conversionsを使用します。配信後も`rclcpp::spin`で稼働し、Transient Local QoSによるlate-join subscriberへの配信を維持します。

## 2. 起動パラメータ

| Parameter | 既定値 | 説明 |
|---|---|---|
| `pcd_path` | 空文字 (必須) | 読み込むPCDファイル |
| `frame_id` | `map` | PointCloud2 headerのframe |
| `topic` | `/points_map` | 配信先topic |

`points_map_publisher.launch.py`は`pcd_path`をワークスペース既定の`map_optimized.pcd`、他を表の既定値としてLaunchArgumentにします。独自PCDは`pcd_path:=...`で指定します。

## 3. メッセージ・QoS契約

- Topic: `/points_map` (topic parameterで変更可能)
- 型: `sensor_msgs/msg/PointCloud2`
- Frame: `frame_id` parameter
- Timestamp: ノードのROS clockから、起動時にメッセージ生成した時刻
- QoS: Reliable、Transient Local、history depth 1
- Publish頻度: 起動時に1回。周期タイマーはありません。

Transient Localはpublisherが存続している間、最後のサンプルを保持します。volatile subscriberはdurability互換性のため保持サンプルを受け取れない場合があります。publisher終了後も地図を保持する機能ではありません。

## 4. 処理フロー

1. `pcd_path`, `frame_id`, `topic`をROS parameterから取得します。
2. `pcd_path`が空なら`invalid_argument`を送出します。
3. `pcl::io::loadPCDFile<PointXYZI>`でPCDをロードします。失敗時はファイルパスを含む`runtime_error`を送出します。
4. `pcl::toROSMsg`でPointCloud2へ変換し、headerのframeとtimestampを設定します。
5. Reliable + Transient Local、depth 1のpublisherを作成してメッセージをpublishします。
6. 読み込んだ点数、topic、ファイルパスをINFO logに出し、spinを続けます。

`main`は例外を捕捉してFATAL log、ROS shutdown、終了コード1を返します。正常時はSIGINT等による停止までspinします。

## 5. データ処理・座標系

- PCDの座標値は変更しません。VoxelGrid、CropBox、フィールド変換は行いません。
- PCDはPCL PointXYZIとしてロードし、PointCloud2へ変換します。
- `frame_id`はheaderに付与するだけで、座標変換を意味しません。PCD内の数値座標が指定frameで表現されていることを運用側で保証します。
- NDTノードは地図配信topicを購読せず、PCDファイルを独自に直接ロードします。

## 6. RVizと運用

1. `points_map_publisher.launch.py`を起動します。
2. RVizのFixed Frameを`map`に設定します。
3. PointCloud2 displayを追加し、topicを`/points_map`に設定します。
4. RVizを後から起動する場合も、publisherが動作中でdisplayのQoSが互換なら最後の地図を受信できます。

NDT可視化とまとめて起動する場合は`ndt_matching`の`ndt_localization.launch.py`を利用できます。

## 7. 制約

- PCDファイル全体をメモリに読み込み、メッセージとして一括配信するため、大規模地図ではメモリ、シリアライズ、DDS転送、RViz描画に負荷がかかります。
- Publisherは地図を周期再配信しません。Transient Localの保持はプロセス存続中に限られます。
- frame名を設定してもtf変換は行いません。地図と利用側の座標フレーム整合は運用設定に委ねます。
- QoSが互換でない購読者には地図が届きません。