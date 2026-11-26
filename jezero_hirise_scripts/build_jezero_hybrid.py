#!/usr/bin/env python3
"""Build a two-level Jezero terrain package for Gazebo Harmonic.

Level 1: full USGS HiRISE DTM mosaic, warped to local Mars Transverse Mercator
         and reduced to a 2049 x 2049 heightmap (~10 m/sample).
Level 2: a native 1 m/pixel local 512 m x 512 m world, built by the user's
         existing jezero_world_ctx_trial.py script.

The two levels are emitted as SEPARATE Gazebo worlds deliberately. This avoids
coincident/overlapping heightmap collision surfaces. Runtime tile replacement
or streaming can be added after both datasets are validated.
"""
from __future__ import annotations
import argparse, json, math, os, subprocess, sys
from pathlib import Path

import numpy as np
import rasterio
from rasterio.warp import transform_bounds, reproject, Resampling
from rasterio.transform import from_bounds
from PIL import Image

MARS_R = 3396190.0


def write_world(out: Path, png_name: str, sx: float, sy: float, relief: float, gravity: float):
    model = out / 'jezero_regional' / 'model.sdf'
    media = out / 'jezero_regional' / 'media'
    media.mkdir(parents=True, exist_ok=True)
    model.parent.mkdir(parents=True, exist_ok=True)
    model.write_text(f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="jezero_regional"><static>true</static><link name="link">
    <collision name="collision"><geometry><heightmap>
      <uri>model://jezero_regional/media/{png_name}</uri>
      <size>{sx:.3f} {sy:.3f} {relief:.4f}</size><pos>0 0 0</pos>
    </heightmap></geometry></collision>
    <visual name="visual"><geometry><heightmap>
      <uri>model://jezero_regional/media/{png_name}</uri>
      <size>{sx:.3f} {sy:.3f} {relief:.4f}</size><pos>0 0 0</pos>
      <texture><size>256</size>
        <diffuse>model://jezero_regional/media/regional_diffuse.png</diffuse>
        <normal>model://jezero_regional/media/regional_normal.png</normal>
      </texture>
    </heightmap></geometry></visual>
  </link></model>
</sdf>''', encoding='utf-8')
    (out / 'jezero_regional' / 'model.config').write_text('''<?xml version="1.0"?>
<model><name>jezero_regional</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>Full Jezero HiRISE regional DTM, downsampled for regional simulation.</description></model>''', encoding='utf-8')
    (out / 'jezero_regional_world.sdf').write_text(f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="jezero_regional">
  <physics name="mars_physics" type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <gravity>0 0 -{gravity}</gravity>
  <scene><ambient>0.35 0.28 0.24 1</ambient><background>0.78 0.62 0.50 1</background><shadows>true</shadows></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 100 0 0 0</pose>
    <diffuse>1 0.95 0.88 1</diffuse><direction>-0.35 -0.35 -0.87</direction></light>
  <include><uri>model://jezero_regional</uri></include>
</world></sdf>''', encoding='utf-8')
    launch = out / 'launch_regional.sh'
    launch.write_text('#!/usr/bin/env bash\nDIR="$(cd "$(dirname "$0")" && pwd)"\nexport GZ_SIM_RESOURCE_PATH="$DIR${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"\nexec gz sim -r "$DIR/jezero_regional_world.sdf" "$@"\n', encoding='utf-8')
    launch.chmod(0o755)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--dem', required=True, help='Full USGS HiRISE DTM GeoTIFF')
    ap.add_argument('--generator', default='jezero_world_ctx_trial.py', help='Existing local high-resolution terrain generator')
    ap.add_argument('--out', default='jezero_hybrid')
    ap.add_argument('--regional-pixels', type=int, default=2049, help='Heightmap side; 2049 gives ~10 m sampling')
    ap.add_argument('--local-size', type=float, default=512.0)
    ap.add_argument('--local-res', type=float, default=1.0)
    ap.add_argument('--center-lonlat', type=float, nargs=2, default=[77.4298, 18.4663])
    ap.add_argument('--gravity', type=float, default=3.71)
    args = ap.parse_args()

    dem = Path(args.dem).expanduser().resolve()
    gen = Path(args.generator).expanduser().resolve()
    out = Path(args.out).expanduser().resolve()
    if not dem.is_file(): ap.error(f'DTM not found: {dem}')
    if not gen.is_file(): ap.error(f'Existing terrain generator not found: {gen}')
    if args.regional_pixels < 1025 or (args.regional_pixels - 1) & (args.regional_pixels - 2):
        ap.error('--regional-pixels must be 2^n + 1 (e.g. 1025 or 2049)')
    out.mkdir(parents=True, exist_ok=True)

    print('[1/3] Inspecting full DTM and preparing regional projection...')
    with rasterio.open(dem) as src:
        if src.crs is None: ap.error('Input DTM has no CRS.')
        # IMPORTANT: src.bounds are in the source CRS units. This USGS DTM
        # uses an equirectangular projected CRS, so its y bounds are metres,
        # NOT latitude degrees. Convert the footprint to geographic lon/lat
        # before choosing the centre of the local Mars projection.
        mars_geographic = rasterio.crs.CRS.from_proj4(f'+proj=longlat +R={MARS_R:.0f} +no_defs')
        geo_bounds = transform_bounds(src.crs, mars_geographic, *src.bounds, densify_pts=81)
        lon_w, lat_s, lon_e, lat_n = geo_bounds
        lon0 = (lon_w + lon_e) / 2.0
        lat0 = (lat_s + lat_n) / 2.0
        if not (-90.0 <= lat0 <= 90.0):
            raise RuntimeError(
                f'Could not derive a valid geographic centre from the DTM CRS: lon={lon0}, lat={lat0}. '
                f'Check the GeoTIFF CRS metadata with gdalinfo.'
            )
        dst_crs = rasterio.crs.CRS.from_proj4(
            f'+proj=tmerc +lat_0={lat0:.8f} +lon_0={lon0:.8f} +k=1 +x_0=0 +y_0=0 +R={MARS_R:.0f} +units=m +no_defs')
        bounds = transform_bounds(src.crs, dst_crs, *src.bounds, densify_pts=81)
        print(f'  geographic footprint centre: lon {lon0:.6f}, lat {lat0:.6f}')
        left, bottom, right, top = bounds
        width = height = args.regional_pixels
        dst_transform = from_bounds(left, bottom, right, top, width, height)
        regional = np.full((height, width), np.nan, dtype=np.float32)
        print(f'  source: {src.width} x {src.height}, {src.count} band(s)')
        print(f'  projected footprint: {(right-left)/1000:.2f} km x {(top-bottom)/1000:.2f} km')
        print(f'  output heightmap: {width} x {height}')
        print('  Reprojecting/downsampling full mosaic (windowed GDAL warp; not loading full source into RAM)...')
        reproject(source=rasterio.band(src, 1), destination=regional,
                  src_transform=src.transform, src_crs=src.crs, src_nodata=src.nodata,
                  dst_transform=dst_transform, dst_crs=dst_crs, dst_nodata=np.nan,
                  resampling=Resampling.average, num_threads=4, warp_mem_limit=512)

    valid = np.isfinite(regional)
    coverage = float(valid.mean())
    if coverage < 0.98:
        raise RuntimeError(f'Regional output has only {coverage*100:.2f}% valid pixels. Check source coverage/projection before using it.')
    # Fill only tiny edge/no-data gaps from nearest valid sample; large gaps were rejected above.
    if not valid.all():
        from scipy import ndimage
        nearest = ndimage.distance_transform_edt(~valid, return_distances=False, return_indices=True)
        regional[~valid] = regional[tuple(nearest)][~valid]
    zmin, zmax = float(regional.min()), float(regional.max())
    relief = zmax - zmin
    if not np.isfinite(relief) or relief <= 0: raise RuntimeError('Invalid regional elevation range.')
    # 16-bit heightmap preserves far more elevation precision than 8-bit.
    gray = np.clip((regional - zmin) * (65535.0 / relief), 0, 65535).astype(np.uint16)
    regional_dir = out / 'regional_10m'
    media = regional_dir / 'jezero_regional' / 'media'
    media.mkdir(parents=True, exist_ok=True)
    png_name = 'jezero_regional_height.png'
    Image.fromarray(gray, mode='I;16').save(media / png_name)
    # Human-readable elevation preview for checking coverage and relief.
    preview = np.clip((regional - zmin) * (255.0 / relief), 0, 255).astype(np.uint8)
    Image.fromarray(preview, mode='L').save(regional_dir / 'regional_elevation_preview.png')
    # A neutral regolith material; orthomosaic imagery can be draped separately later.
    diffuse = np.zeros((512,512,3), dtype=np.uint8); diffuse[:] = [148, 99, 70]
    Image.fromarray(diffuse, 'RGB').save(media / 'regional_diffuse.png')
    normal = np.zeros((512,512,3), dtype=np.uint8); normal[:] = [128,128,255]
    Image.fromarray(normal, 'RGB').save(media / 'regional_normal.png')
    sx, sy = right-left, top-bottom
    write_world(regional_dir, png_name, sx, sy, relief, args.gravity)
    regional_meta = {
      'source_dem': str(dem), 'source_dimensions_px': [int(src.width), int(src.height)],
      'regional_heightmap_px': [width,height], 'projected_crs': dst_crs.to_string(),
      'projected_bounds_m': [left,bottom,right,top], 'size_m': [sx,sy],
      'effective_spacing_m': [sx/(width-1), sy/(height-1)],
      'source_elevation_min_m': zmin, 'source_elevation_max_m': zmax,
      'relief_m': relief, 'valid_coverage_fraction': coverage,
      'resampling': 'average', 'synthetic_features': False,
      'note': 'Regional overview world. High-resolution local world is generated separately.'}
    (regional_dir/'metadata_regional.json').write_text(json.dumps(regional_meta,indent=2),encoding='utf-8')

    print('[2/3] Building native-resolution local terrain using the existing generator...')
    local_out = out / 'local_1m'
    cmd = [sys.executable, str(gen), '--dem', str(dem), '--out', str(local_out),
           '--size', str(args.local_size), '--res', str(args.local_res),
           '--center-lonlat', str(args.center_lonlat[0]), str(args.center_lonlat[1]),
           '--no-synthetic-features']
    subprocess.run(cmd, check=True)

    print('[3/3] Writing hybrid instructions...')
    readme = f'''JEZERO HYBRID TERRAIN PACKAGE\n\nREGIONAL WORLD (full mosaic, downsampled)\n  cd "{regional_dir}" && ./launch_regional.sh\n\nLOCAL WORLD (native 1 m/pixel, {args.local_size:g} m square)\n  cd "{local_out}" && ./launch.sh\n\nBoth worlds use the same source DTM and Mars gravity. They are intentionally\nseparate at this stage: do not include both overlapping heightmaps in one world,\nbecause their collision geometries would overlap. The regional world is for\nlong-range context and route planning; the local world is for detailed rover\ncontact physics. Runtime switching/streaming between regional and local tiles\nwill require a later Gazebo system plugin or controlled entity replacement.\n'''
    (out/'README_HYBRID.txt').write_text(readme,encoding='utf-8')
    print('\nHybrid terrain package created:', out)
    print('Regional world:', regional_dir/'launch_regional.sh')
    print('Local world:   ', local_out/'launch.sh')
    print('Read:', out/'README_HYBRID.txt')

if __name__ == '__main__':
    main()
