# Jezero world for Gazebo Harmonic (ROS 2 Jazzy)

`jezero_world.py` turns a real HiRISE/CTX DEM of Jezero crater into a Gazebo Harmonic world:
heightmap terrain, fractal detail, small craters, a statistical rock field, Mars gravity, a sun,
and tiled regolith textures.

## 1. Install

```bash
pip install numpy scipy pillow matplotlib rasterio
```

## 2. Get the Jezero DEM (USGS Astrogeology, public domain)

Mars 2020 TRN HiRISE DTM mosaic, about 1 m per pixel, 1.8 GB, equirectangular on the Mars sphere:

```
https://planetarymaps.usgs.gov/mosaic/mars2020_trn/HiRISE/JEZ_hirise_soc_006_DTM_MOLAtopography_DeltaGeoid_1m_Eqc_latTs0_lon0_blend40.tif
```

Other products on the USGS Astrogeology site: a CTX DEM covering all of Jezero at 20 m per pixel
(about 87 MB, good for a first test), and the Mars Sample Return TRN HiRISE DTM mosaics that extend
west from the crater floor. rasterio can also read a URL directly (`--dem https://...`), which
should fetch only the window you need; I have not tested that.

## 3. Build the world

```bash
python3 jezero_world.py \
    --dem JEZ_hirise_soc_006_DTM_MOLAtopography_DeltaGeoid_1m_Eqc_latTs0_lon0_blend40.tif \
    --center-lonlat 77.4298 18.4663 \
    --size 256 --res 0.25 \
    --out jezero_out
./jezero_out/launch.sh
```

`launch.sh` sets `GZ_SIM_RESOURCE_PATH` and runs `gz sim -r jezero_world.sdf`.
Check `jezero_out/preview.png` and `metadata.json` (it reports the ground height at the origin;
spawn your rover slightly above that).

## 4. First-run check: heightmap orientation (do this once)

The world contains a red pole (`peak_marker`) on the highest point of the terrain. If the pole
stands on the highest ground, the orientation is right. If it floats or is buried, Gazebo's Y
axis for the heightmap is flipped relative to what the script assumed, so rerun with `--flip-y`.
The rocks use the same mapping, so this also decides whether they sit on the ground.
Remove the pole later with `--no-marker`.

## 5. What is real and what is placeholder

| Part | Source | Status |
|---|---|---|
| Large-scale terrain | USGS HiRISE/CTX DEM | Real data. Equirectangular x-scaling is corrected (checked on a synthetic DEM to 1 mm RMS). |
| Detail below the DEM resolution | Fractal noise (`--detail-rms`, `--hurst`) | Stylised, not measured. |
| Rocks | Golombek-Huertas exponential model, `F(D) = k exp(-q D)`, `q = 1.79 + 0.152/k` | Model is published. **`--rock-k` default 0.03 is a placeholder**: InSight is about 3%, Phoenix 2%, Spirit 5%. Look up a Jezero value in the Golombek et al. rock-abundance papers and pass it in. |
| Craters | Power law (`--crater-density`, `--crater-slope`) with a simple bowl-and-rim profile | Placeholder. Replace with a published production function if you need defensible statistics. |
| Texture | Procedural tileable regolith | Not the HiRISE orthoimage. Heightmap textures tile; they cannot be draped over the terrain. |

Rocks below `--mesh-rock-min` (0.6 m) are baked into the heightmap. Larger rocks are separate mesh
models with their own collision. Rocks smaller than about 1.5 grid cells are poorly resolved, so
for finer rocks lower `--res` (and `--size`) together.

## 6. Limitations

* I could not run Gazebo where I built this. I checked the generated files, XML well-formedness,
  heightmap values against an analytic surface, rock placement against the terrain file, and the
  marker position. I have not seen the world render in Gazebo Harmonic, so treat the first launch as
  the real test.
* No wheel slip or soil deformation. Add a terramechanics model separately.
* Lighting is one directional sun with shadows; no atmosphere or dust.
