JEZERO HYBRID TERRAIN PACKAGE

Copy build_jezero_hybrid.py into the same folder as jezero_world_ctx_trial.py.
Run it from the activated project virtual environment:

python build_jezero_hybrid.py \
  --dem "/absolute/path/to/your/USGS_HiRISE_DTM.tif" \
  --generator ./jezero_world_ctx_trial.py \
  --out ./jezero_hybrid

It builds:
  jezero_hybrid/regional_10m/   Full mosaic at about 10 m/sample
  jezero_hybrid/local_1m/       512 m x 512 m native 1 m/pixel local world

Launch regional world:
  cd jezero_hybrid/regional_10m && ./launch_regional.sh

Launch local high-resolution world:
  cd jezero_hybrid/local_1m && ./launch.sh

The two are separate worlds deliberately to avoid overlapping collision
heightmaps. Dynamic high-resolution tile loading is a later integration step.
