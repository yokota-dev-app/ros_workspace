#!/usr/bin/env python3
import argparse
from pathlib import Path
import cv2
import numpy as np


def load_xyzi_pcd(pcd_path: Path) -> tuple[np.ndarray, np.ndarray]:
    """save_xyzi_pcd で書き出したバイナリ/ASCII PCD (x, y, z, intensity) を読み込む"""
    header_lines = []
    with pcd_path.open("rb") as f:
        while True:
            line = f.readline()
            if not line:
                raise ValueError("Invalid PCD header: DATA line not found.")
            decoded = line.decode("ascii", errors="ignore").strip()
            header_lines.append(decoded)
            if decoded.startswith("DATA"):
                data_format = decoded.split()[1].lower()
                break

        n_points = 0
        for h in header_lines:
            if h.startswith("POINTS"):
                n_points = int(h.split()[1])

        if data_format == "binary":
            dtype = np.dtype([
                ("x", "<f4"),
                ("y", "<f4"),
                ("z", "<f4"),
                ("intensity", "<f4"),
            ])
            raw = np.frombuffer(f.read(n_points * 16), dtype=dtype)
            xyz = np.column_stack([raw["x"], raw["y"], raw["z"]]).astype(np.float32)
            intensity = raw["intensity"].astype(np.float32)
        elif data_format == "ascii":
            arr = np.loadtxt(f, dtype=np.float32)
            xyz = arr[:, :3]
            intensity = arr[:, 3]
        else:
            raise ValueError(f"Unsupported PCD DATA format: {data_format}")

    return xyz, intensity


def write_world_file(pgw_path: Path, top_left_x: float, top_left_y: float, pixel_size: float):
    """
    Esri World File (.pgw) を書き出す。
    5行目・6行目は左上ピクセルの「中心」座標を指定する仕様。
    """
    center_x = top_left_x + (pixel_size * 0.5)
    center_y = top_left_y - (pixel_size * 0.5)
    lines = [
        f"{pixel_size:.10f}",
        "0.0000000000",
        "0.0000000000",
        f"{-pixel_size:.10f}",
        f"{center_x:.10f}",
        f"{center_y:.10f}",
    ]
    with pgw_path.open("w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def generate_tiled_maps(
    pcd_path: Path,
    out_dir: Path,
    pixel_size: float = 0.05,
    tile_pixels: int = 1200,
    prefix: str = "ground_map",
    skip_empty_tiles: bool = True,
    contrast: float = 1.25,
):
    out_dir.mkdir(parents=True, exist_ok=True)
    if contrast <= 0:
        raise ValueError("contrast must be greater than 0")

    print(f"Loading point cloud from: {pcd_path} ...")
    xyz, intensity = load_xyzi_pcd(pcd_path)
    print(f"Loaded {len(xyz)} points.")

    if len(xyz) == 0:
        print("No points found. Exiting.")
        return

    # タイル1枚あたりの実空間サイズ (0.05m * 1200px = 60.0m)
    tile_meter = pixel_size * tile_pixels

    # 全タイル間で明るさ（コントラスト）を統一するため、全体の2%〜98%パーセンタイルを算出
    lo, hi = np.percentile(intensity, [2.0, 98.0])
    if hi <= lo:
        hi = lo + 1e-6
    print(f"Intensity normalization range (2%-98%): [{lo:.4f}, {hi:.4f}]")
    print(f"Contrast factor: {contrast:.2f}")

    # タイル基準原点を tile_meter の倍数にスナップして座標系を綺麗に揃える
    min_x, max_x = float(np.min(xyz[:, 0])), float(np.max(xyz[:, 0]))
    min_y, max_y = float(np.min(xyz[:, 1])), float(np.max(xyz[:, 1]))

    grid_origin_x = np.floor(min_x / tile_meter) * tile_meter
    grid_origin_y = np.floor(min_y / tile_meter) * tile_meter

    n_tiles_x = int(np.floor((max_x - grid_origin_x) / tile_meter)) + 1
    n_tiles_y = int(np.floor((max_y - grid_origin_y) / tile_meter)) + 1
    print(f"Tile size: {tile_pixels}x{tile_pixels} px ({tile_meter:.1f}m x {tile_meter:.1f}m)")
    print(f"Total grid layout: {n_tiles_x} (X) x {n_tiles_y} (Y) tiles")

    # 各点がどのタイル (tx, ty) に属するかを一括計算
    tx_all = np.floor((xyz[:, 0] - grid_origin_x) / tile_meter).astype(np.int32)
    ty_all = np.floor((xyz[:, 1] - grid_origin_y) / tile_meter).astype(np.int32)

    saved_count = 0
    for ty in range(n_tiles_y):
        for tx in range(n_tiles_x):
            mask_tile = (tx_all == tx) & (ty_all == ty)
            if skip_empty_tiles and not np.any(mask_tile):
                continue

            tile_min_x = grid_origin_x + tx * tile_meter
            tile_max_y = grid_origin_y + (ty + 1) * tile_meter

            pts_x = xyz[mask_tile, 0]
            pts_y = xyz[mask_tile, 1]
            pts_i = intensity[mask_tile]

            # ピクセル座標へ変換 (左上原点: X右向き, Y下向き)
            col = np.clip(
                np.floor((pts_x - tile_min_x) / pixel_size).astype(np.int32),
                0,
                tile_pixels - 1,
            )
            row = np.clip(
                np.floor((tile_max_y - pts_y) / pixel_size).astype(np.int32),
                0,
                tile_pixels - 1,
            )

            sum_grid = np.zeros((tile_pixels, tile_pixels), dtype=np.float64)
            cnt_grid = np.zeros((tile_pixels, tile_pixels), dtype=np.int32)

            flat_idx = row * tile_pixels + col
            np.add.at(sum_grid.ravel(), flat_idx, pts_i)
            np.add.at(cnt_grid.ravel(), flat_idx, 1)

            valid_px = cnt_grid > 0
            if skip_empty_tiles and not np.any(valid_px):
                continue

            mean_i = np.zeros((tile_pixels, tile_pixels), dtype=np.float32)
            mean_i[valid_px] = (sum_grid[valid_px] / cnt_grid[valid_px]).astype(np.float32)

            norm = np.clip((mean_i - lo) / (hi - lo), 0.0, 1.0)
            norm = np.clip((norm - 0.5) * contrast + 0.5, 0.0, 1.0)
            gray_u8 = np.round(norm * 255.0).astype(np.uint8)

            # 透過付きグレースケール (BGRA: B=G=R=gray_u8, A=255 where valid else 0)
            alpha_u8 = np.where(valid_px, 255, 0).astype(np.uint8)
            bgra = np.dstack([gray_u8, gray_u8, gray_u8, alpha_u8])

            tile_stem = f"{prefix}_y{ty:03d}_x{tx:03d}"
            png_path = out_dir / f"{tile_stem}.png"
            pgw_path = out_dir / f"{tile_stem}.pgw"

            cv2.imwrite(str(png_path), bgra)
            write_world_file(pgw_path, tile_min_x, tile_max_y, pixel_size)
            saved_count += 1

    print(f"Done. Generated {saved_count} PNG + PGW tile pairs in '{out_dir}'.")


def main():
    parser = argparse.ArgumentParser(
        description="Convert ground_points.pcd into tiled PNG + PGW grayscale maps for QGIS."
    )
    parser.add_argument(
        "--pcd",
        type=Path,
        default=Path("ground_points.pcd"),
        help="Input PCD file path (default: ground_points.pcd)",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path("qgis_tiles"),
        help="Output directory for PNG and PGW files",
    )
    parser.add_argument(
        "--pixel-size",
        type=float,
        default=0.05,
        help="Meters per pixel (default: 0.05 = 5cm)",
    )
    parser.add_argument(
        "--tile-pixels",
        type=int,
        default=1200,
        help="Width and height of each tile in pixels (default: 1200)",
    )
    parser.add_argument(
        "--prefix",
        type=str,
        default="ground_map",
        help="Filename prefix for output tiles",
    )
    parser.add_argument(
        "--contrast",
        type=float,
        default=1.5,
        help="Contrast factor around mid-gray (default: 1.25; use 1.0 for unchanged contrast)",
    )
    args = parser.parse_args()

    generate_tiled_maps(
        pcd_path=args.pcd,
        out_dir=args.out_dir,
        pixel_size=args.pixel_size,
        tile_pixels=args.tile_pixels,
        prefix=args.prefix,
        contrast=args.contrast,
    )


if __name__ == "__main__":
    main()