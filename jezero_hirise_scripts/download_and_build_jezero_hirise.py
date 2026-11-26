#!/usr/bin/env python3
"""Download the USGS Jezero HiRISE DTM and build a 512 m Gazebo Harmonic world.

Place this file in the SAME folder as jezero_world_ctx_trial.py, then run:
    python download_and_build_jezero_hirise.py

The GeoTIFF is about 1.8 GB. Download is streamed to disk and can resume
when the server supports HTTP byte ranges. The full mosaic is not loaded into RAM.
"""
from __future__ import annotations
import os
import sys
import time
import urllib.request
import urllib.error
import subprocess
from pathlib import Path

URL = (
    "https://planetarymaps.usgs.gov/mosaic/mars2020_trn/HiRISE/"
    "JEZ_hirise_soc_006_DTM_MOLAtopography_DeltaGeoid_1m_Eqc_latTs0_lon0_blend40.tif"
)
TIFF_NAME = URL.rsplit("/", 1)[-1]
GENERATOR_NAME = "jezero_world_ctx_trial.py"
OUTPUT_DIR = "jezero_hirise_512m"


def download_resumable(url: str, destination: Path) -> None:
    part = destination.with_suffix(destination.suffix + ".part")
    existing = part.stat().st_size if part.exists() else 0

    headers = {"User-Agent": "Jezero-Gazebo-DTM-downloader/1.0"}
    if existing:
        headers["Range"] = f"bytes={existing}-"

    request = urllib.request.Request(url, headers=headers)
    try:
        response = urllib.request.urlopen(request, timeout=60)
    except urllib.error.HTTPError as exc:
        # If the server rejects a resume request, restart from byte zero.
        if existing and exc.code in (400, 416):
            print("Server did not accept resume; restarting download from zero.")
            part.unlink(missing_ok=True)
            return download_resumable(url, destination)
        raise

    status = getattr(response, "status", response.getcode())
    if existing and status != 206:
        print("Server did not provide a partial response; restarting from zero.")
        response.close()
        part.unlink(missing_ok=True)
        return download_resumable(url, destination)

    mode = "ab" if existing and status == 206 else "wb"
    content_range = response.headers.get("Content-Range", "")
    total = None
    if "/" in content_range:
        try:
            total = int(content_range.rsplit("/", 1)[1])
        except ValueError:
            pass
    if total is None:
        length = response.headers.get("Content-Length")
        if length and length.isdigit():
            total = int(length) + (existing if mode == "ab" else 0)

    print(f"Downloading USGS DTM to: {destination.resolve()}")
    if total:
        print(f"Expected size: {total / (1024**3):.2f} GiB")
    started = time.time()
    downloaded = existing if mode == "ab" else 0
    last_report = 0.0
    with response, open(part, mode) as out:
        while True:
            chunk = response.read(8 * 1024 * 1024)
            if not chunk:
                break
            out.write(chunk)
            downloaded += len(chunk)
            now = time.time()
            if now - last_report >= 1.0:
                elapsed = max(now - started, 0.001)
                rate = (downloaded - existing) / elapsed / (1024**2)
                if total:
                    pct = 100 * downloaded / total
                    print(f"\r{pct:5.1f}%  {downloaded/(1024**3):.2f}/{total/(1024**3):.2f} GiB  {rate:.1f} MiB/s", end="", flush=True)
                else:
                    print(f"\r{downloaded/(1024**3):.2f} GiB downloaded  {rate:.1f} MiB/s", end="", flush=True)
                last_report = now
    print()
    part.replace(destination)
    print("Download complete.")


def main() -> int:
    folder = Path(__file__).resolve().parent
    dem_path = folder / TIFF_NAME
    generator = folder / GENERATOR_NAME

    if not generator.is_file():
        print(f"ERROR: Could not find {GENERATOR_NAME} beside this script.")
        print("Copy jezero_world_ctx_trial.py into this same folder and run again.")
        return 2

    if not dem_path.is_file():
        try:
            download_resumable(URL, dem_path)
        except Exception as exc:
            print(f"Download failed: {exc}")
            print("Run this script again to resume if a .part file was left behind.")
            return 1
    else:
        print(f"Using existing downloaded file: {dem_path}")

    # 512 m at 1 m spacing -> 513 x 513 grid (Gazebo 2^n + 1 heightmap).
    command = [
        sys.executable, str(generator),
        "--dem", str(dem_path),
        "--out", str(folder / OUTPUT_DIR),
        "--size", "512",
        "--res", "1.0",
        "--center-lonlat", "77.4298", "18.4663",
        "--no-synthetic-features",
    ]
    print("\nBuilding the 512 m x 512 m terrain from measured HiRISE elevations...")
    print("Command:", " ".join(f'"{x}"' if " " in x else x for x in command))
    result = subprocess.run(command, cwd=folder)
    if result.returncode:
        print("Terrain generation failed. The downloaded GeoTIFF is kept, so you do not need to download it again.")
        return result.returncode

    print("\nFinished. Gazebo world files are in:", folder / OUTPUT_DIR)
    print("On Ubuntu, launch with:")
    print(f'  cd "{folder / OUTPUT_DIR}" && ./launch.sh')
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
