#!/usr/bin/env python3
"""
FAST-LIO 3D PCD → 2D OccupancyGrid (PGM + YAML)
用法: python3 pcd_to_map.py input.pcd output_prefix [--resolution 0.05] [--min_z 0.4] [--max_z 1.2]
"""
import argparse
import numpy as np
import open3d as o3d
from PIL import Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', help='Input PCD file')
    parser.add_argument('output', help='Output prefix (e.g. my_map → my_map.pgm + my_map.yaml)')
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--min_z', type=float, default=0.4)
    parser.add_argument('--max_z', type=float, default=1.2)
    parser.add_argument('--occupied_thresh', type=float, default=0.15,
                        help='Cell occupied if point density > this ratio of max')
    args = parser.parse_args()

    # 读 PCD
    pcd = o3d.io.read_point_cloud(args.input)
    pts = np.asarray(pcd.points)
    print(f"Loaded {len(pts)} points from {args.input}")

    # 高度切片
    mask = (pts[:, 2] >= args.min_z) & (pts[:, 2] <= args.max_z)
    pts_2d = pts[mask][:, :2]  # (N, 2)
    print(f"Height filter [{args.min_z}, {args.max_z}]: {len(pts_2d)} points")

    if len(pts_2d) == 0:
        print("ERROR: No points in height range!")
        return

    # 网格化
    x_min, y_min = pts_2d.min(axis=0)
    x_max, y_max = pts_2d.max(axis=0)
    print(f"Bounds: X [{x_min:.2f}, {x_max:.2f}] Y [{y_min:.2f}, {y_max:.2f}]")

    res = args.resolution
    width = int(np.ceil((x_max - x_min) / res)) + 1
    height = int(np.ceil((y_max - y_min) / res)) + 1

    # 计数每格点数
    col = ((pts_2d[:, 0] - x_min) / res).astype(int)
    row = ((pts_2d[:, 1] - y_min) / res).astype(int)
    valid = (col >= 0) & (col < width) & (row >= 0) & (row < height)
    col, row = col[valid], row[valid]

    grid = np.zeros((height, width), dtype=np.int32)
    np.add.at(grid, (row, col), 1)

    # 二值化: 点数 > occupied_thresh * max → occupied
    if grid.max() > 0:
        threshold = args.occupied_thresh * grid.max()
        occupied = grid > threshold
    else:
        occupied = grid > 0

    # 输出 PGM (0=free, 100=unknown, 0-100 gray, 黑色=occupied)
    pgm = np.full((height, width), 205, dtype=np.uint8)  # 灰=unknown
    pgm[np.logical_not(occupied)] = 254  # 白=free
    pgm[occupied] = 0  # 黑=occupied

    pgm_path = f"{args.output}.pgm"
    Image.fromarray(pgm).save(pgm_path)
    print(f"Saved: {pgm_path} ({width}x{height})")

    # 输出 YAML
    origin_x = x_min
    origin_y = y_min
    yaml_content = f"""image: {pgm_path}
mode: trinary
resolution: {res}
origin: [{origin_x}, {origin_y}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
"""
    yaml_path = f"{args.output}.yaml"
    with open(yaml_path, 'w') as f:
        f.write(yaml_content)
    print(f"Saved: {yaml_path}")


if __name__ == '__main__':
    main()
