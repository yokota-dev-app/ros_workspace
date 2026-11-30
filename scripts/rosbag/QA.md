# 技術面接 想定質問と回答例

### Q1. KITTIの`.bin`をPointCloud2へ変換するとき、何を保証しますか。

**回答例:** バイナリをfloat32列として読み込み、要素数が4の倍数であることを検証してからXYZIにreshapeします。PointCloud2は各点16byte、x/y/z/intensityを各offset 0/4/8/12、little-endian float32として定義し、`height=1`、`width=点数`、`row_step=point_step×width`を設定します。

### Q2. ROS時刻はどのように作っていますか。

**回答例:** `times.txt`の秒単位時刻をナノ秒へ変換して`--base-time-ns`の基準epochに加算します。同じ時刻をROSメッセージヘッダーとrosbag writerの記録時刻に使うため、LiDAR、画像、姿勢の同期が保たれます。

### Q3. 画像とLiDARをどのように同期させますか。

**回答例:** ファイル名順に並べたLiDAR、画像、times.txtを同じインデックスで対応付けます。3種類の件数が一致しなければ変換を中止し、暗黙の切り捨てや誤った同期を避けます。

### Q4. 任意のpose fileにはどの形式を期待しますか。

**回答例:** 各行にKITTI形式の3x4剛体変換行列を行優先の12個の数値で記述します。回転部分から正規化したクォータニオンを計算し、並進部分とともにPoseStampedと任意のTFへ書きます。

### Q5. `/tf`と`/tf_static`はどう使い分けていますか。

**回答例:** pose fileがある場合、各時刻の`world_frame_id -> pose_child_frame_id`を`/tf`へ記録します。base frameとLiDAR frameが異なる場合は単位回転・ゼロ並進の静的変換を`/tf_static`へ1回記録します。この静的変換は簡易値なので、実センサー外部較正が必要なら実値に置き換えるべきです。

### Q6. 入力ファイルの不整合や出力衝突にはどう対処しますか。

**回答例:** velodyne、times、画像の件数を照合し、姿勢があれば姿勢件数も確認します。出力パスが存在する場合は`FileExistsError`で止め、既存bagを誤って上書きしない設計です。

### Q7. 大規模データセットで注意すべき点は何ですか。

**回答例:** 変換時はフレームごとに読んで逐次書き込みますが、画像と点群の全ファイル名リストはメモリに保持します。I/O速度、MCAP writerプラグインの有無、ディスク容量を確認し、`--max-frames`で小さなシーケンスを先に検証できます。

### Q8. KITTI Raw driveの異なるセンサー時刻をどう扱いますか。

**回答例:** 各センサーの`timestamps.txt`を個別に読み、対応するファイルと組み合わせます。ナノ秒精度を保持してUTC時刻に変換し、全センサーイベントを時刻順にマージしてbagへ記録します。

### Q9. OXTSデータはどのROSメッセージに入りますか。

**回答例:** 姿勢・車体軸角速度・加速度は`sensor_msgs/msg/Imu`、車体前後左右上下の速度とwf/wl/wu角速度は`geometry_msgs/msg/TwistStamped`、位置は`NavSatFix`に記録します。さらに`Float64MultiArray`にも30列すべてをdataformat順で保持し、標準メッセージで表現しないaccuracyやmode値を失わないようにします。

### Q10. Raw変換を小さく試す方法は何ですか。

**回答例:** `--max-messages`で時刻順の先頭レコード数を制限します。これはセンサーレコードの上限であり、OXTSの1レコードからは4つのtopic messageが出力されます。