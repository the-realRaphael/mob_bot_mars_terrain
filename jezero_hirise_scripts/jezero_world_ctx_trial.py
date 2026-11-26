#!/usr/bin/env python3
"""
jezero_world.py: build a Gazebo Harmonic world of a real Mars site from a DEM GeoTIFF.

Pipeline
  1. Crop a square window (ground metres) from a HiRISE/CTX DEM. Equirectangular
     DEMs (the USGS Jezero products) are corrected for east-west stretching.
  2. Resample to a (2^n + 1) square grid, which Gazebo heightmaps expect.
  3. Add fractal detail below the source resolution (stylised, not measured).
  4. Stamp small synthetic craters (power-law placeholder statistics).
  5. Place rocks from the Golombek-Huertas exponential model
        F_k(D) = k * exp(-q(k) * D),  q(k) = 1.79 + 0.152 / k
     Small rocks are baked into the heightmap; large rocks become mesh models.
  6. Write a world: heightmap terrain, rock field, Mars gravity, sun, tiled
     regolith textures, and a red marker pole on the highest point (used to check
     the heightmap's Y orientation, see README).

Requires: numpy scipy pillow matplotlib rasterio
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from scipy import ndimage

R_MARS = 3396190.0  # metres, sphere used by the USGS equirectangular products


def die(msg):
    sys.exit("error: " + msg)


# --------------------------------------------------------------------------- DEM
def is_eqc(crs):
    try:
        w = crs.to_wkt().lower()
    except Exception:
        return False
    return any(s in w for s in ("equidistant cylindrical", "equidistant_cylindrical",
                                "equirectangular", "plate_carree", "plate carree"))


def load_window(a):
    import rasterio
    with rasterio.open(a.dem) as src:
        t = src.transform
        if t.b or t.d or t.e >= 0:
            die("DEM must be north-up and unrotated")
        detected = src.crs is not None and is_eqc(src.crs)
        eqc = detected and not a.no_eqc_correct
        if a.center_xy:
            cx, cy = a.center_xy
        elif a.center_lonlat:
            if not detected:
                die("--center-lonlat needs an equirectangular DEM; use --center-xy")
            lon, lat = a.center_lonlat
            cx = a.radius * math.radians(lon - a.lon0)
            cy = a.radius * math.radians(lat)
        else:
            b = src.bounds
            cx, cy = (b.left + b.right) / 2, (b.bottom + b.top) / 2
        lat0 = math.degrees(cy / a.radius) if detected else None
        xs = (math.cos(math.radians(lat0)) / math.cos(math.radians(a.eqc_lat_ts))) if eqc else 1.0
        hx, hy = a.size / 2 / xs, a.size / 2
        c0, c1 = (cx - hx - t.c) / t.a, (cx + hx - t.c) / t.a
        r0, r1 = (t.f - (cy + hy)) / -t.e, (t.f - (cy - hy)) / -t.e
        m = 6
        col_off, row_off = math.floor(c0) - m, math.floor(r0) - m
        w, h = math.ceil(c1) - math.floor(c0) + 2 * m, math.ceil(r1) - math.floor(r0) + 2 * m
        if col_off < 0 or row_off < 0 or col_off + w > src.width or row_off + h > src.height:
            die("requested window falls outside the DEM; change the center or --size")
        from rasterio.windows import Window
        arr = src.read(1, window=Window(col_off, row_off, w, h)).astype(np.float64)
        bad = ~np.isfinite(arr) | (arr <= -1e30)
        if src.nodata is not None:
            bad |= arr == src.nodata
        if bad.any():
            frac = bad.mean()
            print(f"  nodata in window: {100 * frac:.2f}% (filled from nearest valid)")
            if frac > 0.2:
                die("more than 20% of the window is nodata; pick another center")
            idx = ndimage.distance_transform_edt(bad, return_distances=False, return_indices=True)
            arr = arr[tuple(idx)]
        return dict(arr=arr, t=t, col_off=col_off, row_off=row_off, cx=cx, cy=cy,
                    xs=xs, lat0=lat0, eqc=eqc, src_res=max(abs(t.a) * xs, abs(t.e)))


def resample(win, size, N):
    t = win["t"]
    u = np.arange(N) / (N - 1)
    px = win["cx"] + (u - 0.5) * size / win["xs"]
    py = win["cy"] + (0.5 - u) * size
    cols = (px - t.c) / t.a - win["col_off"] - 0.5
    rows = (t.f - py) / -t.e - win["row_off"] - 0.5
    cc, rr = np.meshgrid(cols, rows)
    return ndimage.map_coordinates(win["arr"], [rr, cc], order=3, mode="nearest")


# ------------------------------------------------------------- terrain features
def fractal_detail(N, s, src_res, rms, hurst, rng):
    if rms <= 0:
        return np.zeros((N, N))
    if s >= 0.99 * src_res:
        print("  grid is not finer than the source DEM; skipping fractal detail")
        return np.zeros((N, N))
    k1 = np.fft.fftfreq(N, d=s)
    k = np.hypot(*np.meshgrid(k1, k1))
    k[0, 0] = 1.0
    kc = 1.0 / (2 * src_res)  # only add wavelengths the source DEM cannot represent
    hp = np.clip((k - 0.5 * kc) / (0.5 * kc), 0, 1)
    hp = hp * hp * (3 - 2 * hp)
    F = np.fft.fft2(rng.standard_normal((N, N))) * k ** (-(hurst + 1.0)) * hp
    F[0, 0] = 0
    d = np.fft.ifft2(F).real
    return d * (rms / d.std())


def stamp_crater(z, ci, cj, Rm, s, depth_ratio):
    N = z.shape[0]
    D = 2 * Rm
    depth, rim = depth_ratio * D, 0.04 * D
    n = int(3 * Rm / s) + 1
    i0, i1, j0, j1 = max(0, ci - n), min(N, ci + n + 1), max(0, cj - n), min(N, cj + n + 1)
    ii, jj = np.mgrid[i0:i1, j0:j1]
    q = np.hypot(ii - ci, jj - cj) * s / Rm
    prof = np.where(q < 1, -depth * (1 - q ** 2) + rim * q ** 2, rim * np.maximum(q, 1) ** -3.0)
    z[i0:i1, j0:j1] += prof * np.clip(3 - q, 0, 1)


def sample_rock_diameters(area, k, dmin, dmax, rng, max_rocks):
    q = 1.79 + 0.152 / k
    D = np.linspace(dmin, dmax, 4000)
    n = k * q * np.exp(-q * D) / (np.pi * D ** 2 / 4.0)  # rocks per m^2 per metre of diameter
    cum = np.concatenate([[0.0], np.cumsum(0.5 * (n[1:] + n[:-1]) * np.diff(D))])
    expected = area * cum[-1]
    if expected > max_rocks:
        die(f"model asks for ~{expected:.0f} rocks (max {max_rocks}); raise --rock-dmin or --max-rocks")
    cnt = rng.poisson(expected)
    return np.interp(rng.random(cnt) * cum[-1], cum, D), expected, q


def bake_rock(z, ci, cj, D, h, s):
    N = z.shape[0]
    R = D / 2
    n = int(R / s) + 1
    i0, i1, j0, j1 = max(0, ci - n), min(N, ci + n + 1), max(0, cj - n), min(N, cj + n + 1)
    ii, jj = np.mgrid[i0:i1, j0:j1]
    r2 = ((ii - ci) ** 2 + (jj - cj) ** 2) * s * s / (R * R)
    z[i0:i1, j0:j1] += h * np.sqrt(np.clip(1 - r2, 0, None))


# ------------------------------------------------------------------- rock meshes
def noisy_icosphere(rng, subdiv=2):
    p = (1 + 5 ** 0.5) / 2
    v = [(-1, p, 0), (1, p, 0), (-1, -p, 0), (1, -p, 0), (0, -1, p), (0, 1, p), (0, -1, -p),
         (0, 1, -p), (p, 0, -1), (p, 0, 1), (-p, 0, -1), (-p, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
         (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
         (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(x, float) / np.linalg.norm(x) for x in v]
    for _ in range(subdiv):
        cache, nf = {}, []

        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                m = v[a] + v[b]
                v.append(m / np.linalg.norm(m))
                cache[key] = len(v) - 1
            return cache[key]
        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    v = np.array(v)
    bump = np.zeros(len(v))
    for _ in range(5):  # a few random low-frequency lumps give an angular, rock-like shape
        d = rng.standard_normal(3)
        d /= np.linalg.norm(d)
        bump += rng.uniform(0.04, 0.12) * np.cos(rng.uniform(1.5, 4.0) * (v @ d) + rng.uniform(0, 6.28))
    v = v * (0.5 * (1 + bump + rng.uniform(-0.03, 0.03, len(v))))[:, None]
    f = np.array(f)
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    vn = np.zeros_like(v)
    for k in range(3):
        np.add.at(vn, f[:, k], fn)
    vn /= np.linalg.norm(vn, axis=1, keepdims=True) + 1e-12
    return v, vn, f


def write_obj(path, v, vn, f):
    with open(path, "w") as fh:
        for x in v:
            fh.write("v %.5f %.5f %.5f\n" % tuple(x))
        for x in vn:
            fh.write("vn %.5f %.5f %.5f\n" % tuple(x))
        for a, b, c in f + 1:
            fh.write(f"f {a}//{a} {b}//{b} {c}//{c}\n")


# ---------------------------------------------------------------------- textures
def periodic_noise(n, beta, rng):
    k1 = np.fft.fftfreq(n)
    k = np.hypot(*np.meshgrid(k1, k1))
    k[0, 0] = 1
    F = np.fft.fft2(rng.standard_normal((n, n))) * k ** (-beta / 2)
    F[0, 0] = 0
    x = np.fft.ifft2(F).real
    return x / x.std()


def write_textures(media, rng, n=1024):
    from PIL import Image
    base = np.array([0.58, 0.39, 0.28])
    v = 0.16 * periodic_noise(n, 2.2, rng) + 0.06 * periodic_noise(n, 1.0, rng)
    img = np.clip(base[None, None, :] * (1 + v[:, :, None]), 0, 1)
    Image.fromarray((img * 255).astype(np.uint8)).save(os.path.join(media, "diffuse.png"))
    h = periodic_noise(n, 2.0, rng)
    gx, gy = np.gradient(h)
    nrm = np.dstack([-gx * 6, -gy * 6, np.ones_like(h)])
    nrm /= np.linalg.norm(nrm, axis=2, keepdims=True)
    Image.fromarray(((nrm * 0.5 + 0.5) * 255).astype(np.uint8)).save(os.path.join(media, "normal.png"))


# ------------------------------------------------------------------------- main
CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}</description>
</model>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dem", required=True, help="DEM GeoTIFF path or URL (rasterio can read https via /vsicurl)")
    ap.add_argument("--out", default="jezero_world_out")
    ap.add_argument("--size", type=float, default=256.0, help="square side in metres")
    ap.add_argument("--res", type=float, default=0.25, help="target grid spacing in metres (rounded to 2^n+1 grid)")
    ap.add_argument("--center-lonlat", type=float, nargs=2, metavar=("LON", "LAT"))
    ap.add_argument("--center-xy", type=float, nargs=2, metavar=("X", "Y"), help="centre in DEM CRS units")
    ap.add_argument("--lon0", type=float, default=0.0, help="central meridian of the equirectangular DEM")
    ap.add_argument("--radius", type=float, default=R_MARS)
    ap.add_argument("--eqc-lat-ts", type=float, default=0.0, help="standard parallel of the equirectangular DEM")
    ap.add_argument("--no-eqc-correct", action="store_true")
    ap.add_argument("--detail-rms", type=float, default=0.04, help="fractal detail RMS in metres (0 disables)")
    ap.add_argument("--hurst", type=float, default=0.8)
    ap.add_argument("--crater-density", type=float, default=20.0, help="craters per km^2 with D >= --crater-dmin (placeholder)")
    ap.add_argument("--crater-dmin", type=float, default=3.0)
    ap.add_argument("--crater-dmax", type=float, default=40.0)
    ap.add_argument("--crater-slope", type=float, default=2.0, help="cumulative power-law slope (placeholder)")
    ap.add_argument("--crater-depth-ratio", type=float, default=0.15)
    ap.add_argument("--rock-k", type=float, default=0.03, help="total rock-covered area fraction (0.001 to 0.4)")
    ap.add_argument("--rock-dmin", type=float, default=0.4)
    ap.add_argument("--rock-dmax", type=float, default=3.0)
    ap.add_argument("--mesh-rock-min", type=float, default=0.6, help="rocks at least this wide become mesh models")
    ap.add_argument("--max-rocks", type=int, default=60000)
    ap.add_argument("--sun-elev", type=float, default=45.0)
    ap.add_argument("--sun-az", type=float, default=225.0, help="degrees clockwise from +Y (north)")
    ap.add_argument("--gravity", type=float, default=3.71)
    ap.add_argument("--flip-y", action="store_true", help="use if the marker pole is not on the highest point")
    ap.add_argument("--no-marker", action="store_true")
    ap.add_argument("--no-synthetic-features", action="store_true",
                    help="use only measured DEM elevations; disable added detail, craters and rocks")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    if not 0.001 <= a.rock_k <= 0.4:
        die("--rock-k must be between 0.001 and 0.4")

    rng = np.random.default_rng(a.seed)
    N = 2 ** math.ceil(math.log2(a.size / a.res)) + 1
    s = a.size / (N - 1)
    ysign = -1.0 if a.flip_y else 1.0
    area = a.size ** 2
    print(f"grid {N}x{N}, spacing {s:.4f} m, side {a.size:g} m")

    print("1/5 reading DEM window")
    win = load_window(a)
    print(f"  source ground resolution ~{win['src_res']:.2f} m"
          + (f", equirectangular x-scale {win['xs']:.4f} applied" if win["eqc"] else ", no projection correction"))
    z = resample(win, a.size, N)

    print("2/5 terrain detail")
    if a.no_synthetic_features:
        print("  disabled: preserving measured DEM elevations")
    else:
        z += fractal_detail(N, s, win["src_res"], a.detail_rms, a.hurst, rng)

    print("3/5 craters")
    if a.no_synthetic_features:
        n_cr = 0
        Dc = np.array([], dtype=float)
        print("  disabled: no synthetic craters added")
    else:
        n_cr = rng.poisson(a.crater_density * area / 1e6)
        b, d0, d1 = a.crater_slope, a.crater_dmin, a.crater_dmax
        Dc = d0 / (1 - rng.random(n_cr) * (1 - (d0 / d1) ** b)) ** (1 / b)
        for D in Dc:
            stamp_crater(z, rng.integers(0, N), rng.integers(0, N), D / 2, s, a.crater_depth_ratio)
        print(f"  {n_cr} craters, D {Dc.min() if n_cr else 0:.1f} to {Dc.max() if n_cr else 0:.1f} m")

    print("4/5 rocks")
    if a.no_synthetic_features:
        Dr = np.array([], dtype=float)
        expected, q = 0.0, 1.79 + 0.152 / a.rock_k
        rx = ry = rj = ri = asp = hgt = yaw = np.array([], dtype=float)
        variant = np.array([], dtype=int)
        baked = np.array([], dtype=bool)
        print("  disabled: no synthetic rocks added")
    else:
        if a.rock_dmin < 1.5 * s:
            print(f"  warning: --rock-dmin {a.rock_dmin} m is under 1.5 grid cells ({1.5 * s:.2f} m); baked rocks will be poorly resolved")
        Dr, expected, q = sample_rock_diameters(area, a.rock_k, a.rock_dmin, a.rock_dmax, rng, a.max_rocks)
        margin = 2.0
        rx = rng.uniform(-a.size / 2 + margin, a.size / 2 - margin, len(Dr))
        ry = rng.uniform(-a.size / 2 + margin, a.size / 2 - margin, len(Dr))
        rj = (rx / a.size + 0.5) * (N - 1)
        ri = (0.5 - ysign * ry / a.size) * (N - 1)
        asp = rng.uniform(0.7, 1.0, len(Dr))
        hgt = rng.uniform(0.4, 0.8, len(Dr)) * Dr
        yaw = rng.uniform(0, 2 * math.pi, len(Dr))
        variant = rng.integers(0, 6, len(Dr))
        baked = Dr < a.mesh_rock_min
        for i in np.flatnonzero(baked):
            bake_rock(z, int(round(ri[i])), int(round(rj[i])), Dr[i], 0.5 * hgt[i], s)
    achieved = float(np.sum(np.pi * Dr ** 2 / 4) / area)
    model_cfa = 0.0 if a.no_synthetic_features else a.rock_k * (math.exp(-q * a.rock_dmin) - math.exp(-q * a.rock_dmax))
    print(f"  {len(Dr)} rocks ({int(baked.sum())} baked, {int((~baked).sum())} mesh); "
          f"area fraction {achieved:.4f} vs model {model_cfa:.4f}")

    zmin, zmax = float(z.min()), float(z.max())
    z -= zmin
    relief = zmax - zmin

    def ground(x, y):
        j = (x / a.size + 0.5) * (N - 1)
        i = (0.5 - ysign * y / a.size) * (N - 1)
        return ndimage.map_coordinates(z, [np.atleast_1d(i), np.atleast_1d(j)], order=1, mode="nearest")

    print("5/5 writing world")
    out = os.path.abspath(a.out)
    media = os.path.join(out, "jezero_terrain", "media")
    meshes = os.path.join(out, "jezero_rocks", "meshes")
    os.makedirs(media, exist_ok=True)
    os.makedirs(meshes, exist_ok=True)

    import rasterio
    from rasterio.transform import Affine
    lat_c = win["lat0"] if win["lat0"] is not None else 0.0
    lon_c = (a.center_lonlat[0] if a.center_lonlat else
             (math.degrees(win["cx"] / a.radius) + a.lon0 if win["lat0"] is not None else 0.0))
    crs = (f"+proj=tmerc +lat_0={lat_c:.6f} +lon_0={lon_c:.6f} +k=1 +x_0=0 +y_0=0 "
           f"+R={a.radius:.0f} +units=m +no_defs")
    with rasterio.open(os.path.join(media, "jezero_dem.tif"), "w", driver="GTiff", height=N, width=N,
                       count=1, dtype="float32", crs=crs,
                       transform=Affine(s, 0, -a.size / 2 - s / 2, 0, -s, a.size / 2 + s / 2)) as dst:
        dst.write(z.astype(np.float32), 1)
    write_textures(media, rng)

    for v in range(6):
        write_obj(os.path.join(meshes, f"rock_{v}.obj"), *noisy_icosphere(rng))

    open(os.path.join(out, "jezero_terrain", "model.config"), "w").write(
        CONFIG.format(name="jezero_terrain", desc="Jezero heightmap terrain from a HiRISE/CTX DEM"))
    open(os.path.join(out, "jezero_terrain", "model.sdf"), "w").write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="jezero_terrain">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry><heightmap>
          <uri>model://jezero_terrain/media/jezero_dem.tif</uri>
          <size>{a.size:g} {a.size:g} {relief:.4f}</size>
          <pos>0 0 0</pos>
        </heightmap></geometry>
      </collision>
      <visual name="visual">
        <geometry><heightmap>
          <uri>model://jezero_terrain/media/jezero_dem.tif</uri>
          <size>{a.size:g} {a.size:g} {relief:.4f}</size>
          <pos>0 0 0</pos>
          <texture>
            <size>8</size>
            <diffuse>model://jezero_terrain/media/diffuse.png</diffuse>
            <normal>model://jezero_terrain/media/normal.png</normal>
          </texture>
        </heightmap></geometry>
      </visual>
    </link>
  </model>
</sdf>
""")
    open(os.path.join(out, "jezero_rocks", "model.config"), "w").write(
        CONFIG.format(name="jezero_rocks", desc="Rock meshes used by jezero_world.sdf"))
    open(os.path.join(out, "jezero_rocks", "model.sdf"), "w").write(
        '<?xml version="1.0"?>\n<sdf version="1.9"><model name="jezero_rocks"><static>true</static></model></sdf>\n')

    # mesh rocks, one link each inside a single static model
    links = []
    mi = np.flatnonzero(~baked)
    if len(mi):
        for n_, i in enumerate(mi):
            rr = Dr[i] / 2 * 0.8
            gmin = min(float(ground(rx[i] + dx, ry[i] + dy)[0])
                       for dx, dy in ((0, 0), (rr, 0), (-rr, 0), (0, rr), (0, -rr)))
            zc = gmin + 0.2 * hgt[i]  # about 30% buried
            sc = f"{Dr[i]:.3f} {Dr[i] * asp[i]:.3f} {hgt[i]:.3f}"
            mesh = (f"<geometry><mesh><uri>model://jezero_rocks/meshes/rock_{variant[i]}.obj</uri>"
                    f"<scale>{sc}</scale></mesh></geometry>")
            links.append(
                f'    <link name="rock_{n_}"><pose>{rx[i]:.3f} {ry[i]:.3f} {zc:.3f} 0 0 {yaw[i]:.3f}</pose>\n'
                f'      <collision name="c">{mesh}</collision>\n'
                f'      <visual name="v">{mesh}<material><ambient>0.25 0.18 0.14 1</ambient>'
                f'<diffuse>0.42 0.30 0.23 1</diffuse></material></visual></link>')
    rock_field = ('  <model name="rock_field">\n    <static>true</static>\n' + "\n".join(links) + "\n  </model>\n") if links else ""

    pk = np.unravel_index(int(np.argmax(z)), z.shape)
    px, py = (pk[1] / (N - 1) - 0.5) * a.size, ysign * (0.5 - pk[0] / (N - 1)) * a.size
    marker = "" if a.no_marker else f"""  <model name="peak_marker">
    <static>true</static>
    <pose>{px:.3f} {py:.3f} {z[pk]+3:.3f} 0 0 0</pose>
    <link name="link"><visual name="v">
      <geometry><cylinder><radius>0.15</radius><length>6</length></cylinder></geometry>
      <material><ambient>1 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material>
    </visual></link>
  </model>
"""
    el, az = math.radians(a.sun_elev), math.radians(a.sun_az)
    sd = (-math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), -math.sin(el))
    open(os.path.join(out, "jezero_world.sdf"), "w").write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="jezero">
    <physics name="mars_physics" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <gravity>0 0 -{a.gravity}</gravity>
    <scene>
      <ambient>0.35 0.28 0.24 1</ambient>
      <background>0.78 0.62 0.50 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>1 0.95 0.88 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>{sd[0]:.4f} {sd[1]:.4f} {sd[2]:.4f}</direction>
    </light>
    <include><uri>model://jezero_terrain</uri><name>jezero_terrain</name></include>
{rock_field}{marker}  </world>
</sdf>
""")
    with open(os.path.join(out, "launch.sh"), "w") as fh:
        fh.write('#!/usr/bin/env bash\nDIR="$(cd "$(dirname "$0")" && pwd)"\n'
                 'export GZ_SIM_RESOURCE_PATH="$DIR${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"\n'
                 'exec gz sim -r "$DIR/jezero_world.sdf" "$@"\n')
    os.chmod(os.path.join(out, "launch.sh"), 0o755)

    g0 = float(ground(np.array([0.0]), np.array([0.0]))[0])
    meta = dict(grid=N, spacing_m=s, size_m=a.size, relief_m=relief, source_min_elev_m=zmin,
                ground_z_at_origin=g0, peak_xy=[px, py], peak_z=float(z[pk]),
                craters=int(n_cr), rocks_total=int(len(Dr)), rocks_baked=int(baked.sum()),
                rocks_mesh=int((~baked).sum()), rock_area_fraction=achieved, rock_model_fraction=model_cfa,
                args=vars(a))
    json.dump(meta, open(os.path.join(out, "metadata.json"), "w"), indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d_row, d_east = np.gradient(z, s)
    d_north = -ysign * d_row
    shade = np.clip(-d_east * math.sin(az) * math.cos(el) - d_north * math.cos(az) * math.cos(el)
                    + math.sin(el), 0, 1)
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(shade, cmap="gray", extent=[-a.size / 2, a.size / 2, -a.size / 2, a.size / 2],
              origin="upper" if not a.flip_y else "lower")
    if len(mi):
        ax.scatter(rx[mi], ry[mi], s=4, c="orange")
    ax.plot(px, py, "r^")
    ax.set_title(f"Hillshade preview ({N}x{N}, relief {relief:.1f} m). Orange: mesh rocks, red: marker")
    fig.savefig(os.path.join(out, "preview.png"), dpi=130, bbox_inches="tight")
    print(f"done: {out}\n  ground height at origin {g0:.2f} m (spawn the rover a little above this)\n"
          f"  run: {os.path.join(out, 'launch.sh')}")


if __name__ == "__main__":
    main()
