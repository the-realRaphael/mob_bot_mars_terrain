#!/usr/bin/env python3
"""Crop/reproject a USGS HiRISE orthomosaic to an existing Jezero Gazebo terrain.

Run from the terrain project folder, or pass explicit paths:
  python apply_hirise_orthomosaic.py --ortho /path/to/orthomosaic.tif \
      --terrain ./jezero_hirise_512m

The script reads the large source GeoTIFF through Rasterio's windowed warp,
creates a 2048x2048 PNG matching jezero_dem.tif, and updates the terrain SDF
so the image covers the full 512 m terrain. It does not alter terrain elevation.
"""
import argparse
import os
import re
import sys
import numpy as np
import rasterio
from rasterio.warp import reproject, Resampling
from rasterio.transform import Affine
from PIL import Image


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ortho', required=True, help='USGS orthomosaic GeoTIFF')
    p.add_argument('--terrain', default='jezero_hirise_512m', help='Generated terrain output folder')
    p.add_argument('--pixels', type=int, default=2048, help='Output texture width/height')
    args = p.parse_args()

    dem_path = os.path.join(args.terrain, 'jezero_terrain', 'media', 'jezero_dem.tif')
    sdf_path = os.path.join(args.terrain, 'jezero_terrain', 'model.sdf')
    media = os.path.dirname(dem_path)
    out_png = os.path.join(media, 'hirise_orthomosaic.png')
    if not os.path.isfile(args.ortho):
        sys.exit(f'ERROR: orthomosaic not found: {args.ortho}')
    if not os.path.isfile(dem_path) or not os.path.isfile(sdf_path):
        sys.exit(f'ERROR: cannot find generated terrain files under {args.terrain}')

    with rasterio.open(dem_path) as dem:
        dst_crs = dem.crs
        dt = dem.transform
        width, height = args.pixels, args.pixels
        # Preserve the exact terrain footprint while making a texture-sized raster.
        sx, sy = dem.width / width, dem.height / height
        dst_transform = dt * Affine.scale(sx, sy)
        dst = np.zeros((height, width), dtype=np.float32)
        dst_nodata = np.nan
        print(f'Target texture: {width} x {height}')
        print(f'Terrain CRS: {dst_crs}')
        with rasterio.open(args.ortho) as src:
            if src.crs is None:
                sys.exit('ERROR: orthomosaic has no CRS; cannot align it safely.')
            print(f'Source orthomosaic: {src.width} x {src.height}, {src.count} band(s)')
            print(f'Source CRS: {src.crs}')
            print('Warping only the terrain footprint; the full mosaic is not loaded into RAM...')
            reproject(
                source=rasterio.band(src, 1),
                destination=dst,
                src_transform=src.transform,
                src_crs=src.crs,
                src_nodata=src.nodata,
                dst_transform=dst_transform,
                dst_crs=dst_crs,
                dst_nodata=dst_nodata,
                resampling=Resampling.bilinear,
                num_threads=2,
            )

    valid = np.isfinite(dst)
    if valid.mean() < 0.95:
        print(f'WARNING: only {valid.mean()*100:.1f}% of the output texture has valid image pixels.')
        print('Check that this orthomosaic covers the same location as your DTM.')
    if not valid.any():
        sys.exit('ERROR: no valid orthomosaic pixels overlap the terrain footprint.')

    lo, hi = np.percentile(dst[valid], [1, 99])
    if hi <= lo:
        lo, hi = float(dst[valid].min()), float(dst[valid].max())
    if hi <= lo:
        sys.exit('ERROR: orthomosaic crop has no usable contrast.')
    gray = np.clip((np.nan_to_num(dst, nan=lo) - lo) * (255.0 / (hi - lo)), 0, 255).astype(np.uint8)
    # The 006 USGS orthomosaic is grayscale; RGB channels carry the same measured image.
    rgb = np.repeat(gray[:, :, None], 3, axis=2)
    Image.fromarray(rgb, mode='RGB').save(out_png, optimize=True)
    print(f'Wrote texture: {out_png}')

    with open(sdf_path, 'r', encoding='utf-8') as f:
        sdf = f.read()
    diffuse_uri = 'model://jezero_terrain/media/hirise_orthomosaic.png'
    pattern = r'(<diffuse>).*?(</diffuse>)'
    updated, n = re.subn(pattern, lambda m: m.group(1) + diffuse_uri + m.group(2), sdf, count=1, flags=re.S)
    if n != 1:
        sys.exit('ERROR: could not find the existing <diffuse> entry in model.sdf; texture was created but SDF was not changed.')
    # The existing procedural texture tiled every 8 m. Set it to the full
    # 512 m terrain footprint so the orthomosaic is not repeated in patches.
    updated, size_n = re.subn(r'(<texture>\s*<size>).*?(</size>)',
                              lambda m: m.group(1) + '512' + m.group(2),
                              updated, count=1, flags=re.S)
    if size_n != 1:
        sys.exit('ERROR: could not find the heightmap texture <size> entry in model.sdf.')
    with open(sdf_path, 'w', encoding='utf-8') as f:
        f.write(updated)
    print('Updated terrain model.sdf to use the HiRISE orthomosaic.')
    print('\nNext: close Gazebo, then relaunch the world using ./launch.sh')

if __name__ == '__main__':
    main()
