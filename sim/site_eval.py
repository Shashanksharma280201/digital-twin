#!/usr/bin/env python3
"""Does the site twin get better with every run? Score each version against the sim's true surface.

    ~/dt_data/venvs/dt/bin/python sim/site_eval.py ~/dt_data/sim/house/site

Per version, against the world it was walked in (house, house_day2, house_day3):
  completeness  % of the true surface (sampled every ~3 cm, inside the area the walks cover) that
                has twin surface within 5 cm
  accuracy      median / p90 distance from twin surface to the true surface (cm)
Everything inside a box that changed between days (house.py DAY2/DAY3_CHANGES, grown 0.3 m) is
left out, so the numbers compare like with like.
"""

from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

HOUSE = Path(__file__).resolve().parent / "blender" / "house.py"


def changed_boxes() -> list:
    tree = ast.parse(HOUSE.read_text())
    out = []
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") in ("DAY2_CHANGES", "DAY3_CHANGES"):
            for c in ast.literal_eval(node.value):
                out += [c["box"]] + ([c["to"]] if "to" in c else [])
    return out


def outside(p, boxes, grow=0.3):
    keep = np.ones(len(p), bool)
    for b in boxes:
        lo, hi = np.array(b[0::2]) - grow, np.array(b[1::2]) + grow
        keep &= ~np.all((p >= lo) & (p <= hi), 1)
    return keep


def find(d, key):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key:
                return v
            r = find(v, key)
            if r is not None:
                return r
    return None


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("site", type=Path)
    ap.add_argument("--mesh", type=Path, action="append", default=[],
                    help="also score this mesh (site frame) against the latest version's world")
    a = ap.parse_args()
    site = a.site.expanduser()
    meta = json.loads((site / "site.json").read_text())
    first = Path(meta["versions"][0]["session"]).parent
    ev = json.loads((first / "eval_house.json").read_text())
    T = np.array(find(ev, "T_world_map")) @ np.array(find(ev, "T_world_estimate_aligned"))
    boxes = changed_boxes()
    rows = []
    region = None
    todo = [(v["version"], Path(v["session"]).parent, site / v["dir"] / "products" / "mesh.ply") for v in meta["versions"]]
    todo += [(str(m), Path(meta["versions"][-1]["session"]).parent, m) for m in a.mesh]
    for name, run, mesh_path in todo:
        g = np.load(run / "world" / "mesh_house.npz")
        gt = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(g["vertices"]), o3d.utility.Vector3iVector(g["triangles"]))
        m = o3d.io.read_triangle_mesh(str(mesh_path))
        m.transform(T)
        tv = np.asarray(m.vertices)
        # the area the walks cover (open land far off is not the site): the first version's extent,
        # the same for every version
        if region is None:
            region = np.percentile(tv, 1, 0), np.percentile(tv, 99, 0)
        lo, hi = region
        n = int(gt.get_surface_area() / 0.03 ** 2)
        o3d.utility.random.seed(0)
        gp = np.asarray(gt.sample_points_uniformly(n).points)
        gp = gp[np.all((gp >= lo) & (gp <= hi), 1) & outside(gp, boxes)]
        sc = o3d.t.geometry.RaycastingScene()
        sc.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
        d_gt = sc.compute_distance(o3d.core.Tensor(gp.astype(np.float32))).numpy()
        sg = o3d.t.geometry.RaycastingScene()
        sg.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(gt))
        tri = tv[np.asarray(m.triangles)].mean(1)
        tri = tri[np.all((tri >= lo) & (tri <= hi), 1) & outside(tri, boxes)]
        d_tw = sg.compute_distance(o3d.core.Tensor(tri.astype(np.float32))).numpy()
        rows.append({"version": name, "completeness_pct": round(100 * float((d_gt < 0.05).mean()), 2),
                     "accuracy_median_cm": round(100 * float(np.median(d_tw)), 2),
                     "accuracy_p90_cm": round(100 * float(np.percentile(d_tw, 90)), 2),
                     "twin_triangles": len(m.triangles)})
        print(rows[-1], flush=True)
    (site / "site_eval.json").write_text(json.dumps(rows, indent=2))


if __name__ == "__main__":
    main()
