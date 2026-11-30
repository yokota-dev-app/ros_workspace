# 地図アプリ

このフォルダーには、KITTI rosbag2から3D点群地図を作るSLAMパイプラインと、PCD地図をQGIS用の地理参照付きグレースケールタイルへ変換するツールがあります。

## 1. KITTI SLAM・地図生成

### 入力と依存関係

- 入力: 作業ディレクトリ直下の`kitti_00_all_bag/`。`/velodyne_points`を含むrosbag2 MCAPを想定します。
- Python依存: `kiss-icp`、`numpy`、`open3d`、`rosbags`、`scipy`、`matplotlib`、`gtsam`。
- bagに`/kitti/pose`があれば、軌跡図にGround Truthを重ねます。SLAM最適化への入力ではありません。

### 実行

ワークスペースルートから実行します。設定はスクリプト内の`SlamConfig`で変更します。

```bash
python3 scripts/map/run_kitti_slam.py
```

### 出力

実行したカレントディレクトリに以下を生成します。

- `map_optimized.pcd`: 最適化軌跡に沿って統合したXYZI地図
- `ground_points.pcd`: 車両近傍の路面点群地図（路面点が得られた場合）
- `trajectory.png`: KISS-ICP軌跡、最適化軌跡、利用可能ならGround Truthの比較図

出力ファイルが既に存在する場合の保護・確認はありません。必要な既存データを退避してから実行してください。

## 2. PCDからQGISタイルを生成

`run_kitti_slam.py`の`ground_points.pcd`を入力にします。OpenCVとNumPyが必要です。

```bash
python3 scripts/map/pcd_to_tiled_map.py \
  --pcd ground_points.pcd \
  --out-dir qgis_tiles
```

主なオプション:

| オプション | 既定値 | 説明 |
|---|---:|---|
| `--pcd` | `ground_points.pcd` | 入力PCD |
| `--out-dir` | `qgis_tiles` | タイル保存先 |
| `--pixel-size` | `0.05` | 1画素あたりの地上距離[m] |
| `--tile-pixels` | `1200` | 正方形タイルの幅・高さ[px] |
| `--prefix` | `ground_map` | 出力ファイル名の接頭辞 |
| `--contrast` | `1.5` | 中間グレーを基準としたコントラスト |

タイルごとにPNGとPGWのペアを作ります。空画素はPNGで透明になります。座標系(CRS)はPGWに含まれないため、QGIS側でPCD座標に合うCRSを設定してください。
