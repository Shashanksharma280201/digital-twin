"""Download optional CC0 textures (Poly Haven).

python3 sim/blender/fetch_assets.py [--res 1k]          # colour maps for the outdoor site -> sim/assets/
python3 sim/blender/fetch_assets.py --pbr [--res 2k]    # full PBR sets for the house world -> $DT_DATA/assets/pbr/

common.material() picks up sim/assets/<id>_diff_1k.jpg automatically when present;
the world generator works without them (procedural shaders).

--pbr downloads colour, normal (OpenGL) and roughness maps plus the real-world size of each texture
(Poly Haven ``dimensions``) for house.py, which scales every texture to true size. They are kept
outside the repository (~200 MB at 2k). All assets are CC0.
"""
import argparse
import json
import os
import sys
import urllib.request
from pathlib import Path

ASSETS = Path(__file__).resolve().parent.parent / "assets"
PBR_DIR = Path(os.environ.get("DT_DATA", Path.home() / "dt_data")) / "assets" / "pbr"
TEXTURES = ["concrete_floor", "plywood", "rusty_metal_02", "gravel", "raked_dirt", "asphalt_02",
            "concrete_block_wall"]
# House / construction-site set (house.py). Poly Haven ids.
PBR_TEXTURES = ["concrete_layers_02", "brushed_concrete", "concrete_floor_02", "concrete_floor_worn_001",
                "grey_plaster_02", "plastered_wall", "brick_4", "raw_plank_wall", "oriented_strand_board",
                "plywood", "rusty_metal_02", "rusty_corrugated_iron", "metal_plate", "brown_mud_dry",
                "sandy_gravel", "gravel_floor", "red_laterite_soil_stones", "concrete_block_wall",
                "chipped_concrete"]
PBR_MAPS = {"Diffuse": "diff", "nor_gl": "nor_gl", "Rough": "rough"}
URL = "https://dl.polyhaven.org/file/ph-assets/Textures/jpg/{res}/{id}/{id}_diff_{res}.jpg"
API = "https://api.polyhaven.com"
HEADERS = {"User-Agent": "dt-sim/1.0 (digital-twin construction sim)"}


def _get(url: str) -> bytes:
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=120) as r:
        return r.read()


def fetch_colour(res: str) -> int:
    ASSETS.mkdir(parents=True, exist_ok=True)
    failed = 0
    for tex in TEXTURES:
        out = ASSETS / f"{tex}_diff_1k.jpg"  # common.py looks for the _1k name
        if out.exists():
            print(f"[fetch_assets] have {out.name}")
            continue
        url = URL.format(res=res, id=tex)
        try:
            out.write_bytes(_get(url))
            print(f"[fetch_assets] {url} -> {out}")
        except OSError as exc:
            failed += 1
            print(f"[fetch_assets] FAILED {url}: {exc}", file=sys.stderr)
    (ASSETS / "CREDITS.md").write_text(
        "# Asset credits\n\nTextures from Poly Haven (https://polyhaven.com), CC0. "
        "IDs: " + ", ".join(TEXTURES) + ".\n")
    return failed


def fetch_pbr(res: str) -> int:
    failed = 0
    for tex in PBR_TEXTURES:
        d = PBR_DIR / tex
        d.mkdir(parents=True, exist_ok=True)
        try:
            files = json.loads(_get(f"{API}/files/{tex}"))
            info_path = d / "info.json"
            if not info_path.exists():
                info = json.loads(_get(f"{API}/info/{tex}"))
                info_path.write_text(json.dumps({"id": tex, "dimensions_mm": info.get("dimensions"),
                                                 "name": info.get("name"), "license": "CC0"}, indent=1))
            for key, short in PBR_MAPS.items():
                out = d / f"{short}_{res}.jpg"
                if out.exists():
                    continue
                out.write_bytes(_get(files[key][res]["jpg"]["url"]))
            print(f"[fetch_assets] pbr {tex} ok")
        except (OSError, KeyError, ValueError) as exc:
            failed += 1
            print(f"[fetch_assets] FAILED pbr {tex}: {exc}", file=sys.stderr)
    (PBR_DIR / "CREDITS.md").write_text(
        "# Asset credits\n\nPBR textures from Poly Haven (https://polyhaven.com), CC0. "
        "IDs: " + ", ".join(PBR_TEXTURES) + ".\n")
    return failed


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--res", default=None, choices=["1k", "2k", "4k"])
    parser.add_argument("--pbr", action="store_true", help="house PBR sets into $DT_DATA/assets/pbr")
    args = parser.parse_args()
    failed = fetch_pbr(args.res or "2k") if args.pbr else fetch_colour(args.res or "1k")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
