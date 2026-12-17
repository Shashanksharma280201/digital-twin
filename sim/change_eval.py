#!/usr/bin/env python3
"""Score `dtp update` change detection against the sim's real changes (house.py DAY2_CHANGES / DAY3_CHANGES).

    ~/dt_data/venvs/dt/bin/python sim/change_eval.py --base ~/dt_data/sim/house --update ~/dt_data/sim/house/updates/day2

The update reports changes in the twin's map frame; the eval of the base run gives the map ->
world transform. A real change counts as found when a reported change of the right kind overlaps
it (moved: both ends). Reported changes that overlap no real change are false alarms.
"""

from __future__ import annotations

import argparse
import ast
import json
from pathlib import Path

import numpy as np

HOUSE = Path(__file__).resolve().parent / "blender" / "house.py"


def real_changes(state: str = "day2") -> list[dict]:
    name = f"{state.upper()}_CHANGES"
    tree = ast.parse(HOUSE.read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == name:
            return ast.literal_eval(node.value)
    raise RuntimeError(f"{name} not found")


def find(d, key):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key:
                return v
            r = find(v, key)
            if r is not None:
                return r
    return None


def to_world(T, lo, hi):
    c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    w = c @ T[:3, :3].T + T[:3, 3]
    return w.min(0), w.max(0)


def overlap(a_lo, a_hi, box, grow=0.25):
    """Do two boxes overlap (``box`` = x0, x1, y0, y1, z0, z1), allowing ``grow`` m of slack."""
    b_lo, b_hi = np.array(box[0::2]) - grow, np.array(box[1::2]) + grow
    return bool(np.all(a_lo <= b_hi) and np.all(b_lo <= a_hi))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", type=Path, required=True, help="base sim run (eval_house.json)")
    ap.add_argument("--update", type=Path, required=True, help="dtp update output")
    ap.add_argument("--changes", default="day2", help="which house.py change list: day2 or day3 (vs day 2)")
    a = ap.parse_args()
    ev = json.loads((a.base / "eval_house.json").read_text())
    T = np.array(find(ev, "T_world_map")) @ np.array(find(ev, "T_world_estimate_aligned"))
    upd = json.loads((a.update / "update.json").read_text())
    det = []
    for c in upd["changes"]:
        lo, hi = to_world(T, c["lo"], c["hi"])
        d = {"kind": c["kind"], "lo": lo, "hi": hi, "size_m2": c["size_m2"], "t": c["t_detect"], "used": False}
        if c["kind"] == "moved":
            d["to_lo"], d["to_hi"] = to_world(T, c["to_lo"], c["to_hi"])
        det.append(d)

    # could the new walk see it at all? (surface of the new walk's mesh inside the real change's box)
    import open3d as o3d
    new_session = Path(upd["new"])
    nm = o3d.io.read_triangle_mesh(str(new_session / "products" / "mesh.ply"))
    Tn = T @ np.array(upd["T_base_new"])
    tri = np.asarray(nm.vertices)[np.asarray(nm.triangles)]
    cen = tri.mean(1) @ Tn[:3, :3].T + Tn[:3, 3]
    tri_area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2

    def seen_m2(box, grow=0.1):
        lo, hi = np.array(box[0::2]) - grow, np.array(box[1::2]) + grow
        return float(tri_area[np.all((cen >= lo) & (cen <= hi), 1)].sum())

    rows = []
    for g in real_changes(a.changes):
        ends = [("from", g["box"])] + ([("to", g["to"])] if g["kind"] == "moved" else [])
        found = {}
        for end, box in ends:
            for d in det:
                parts = [(d["lo"], d["hi"])] + ([(d["to_lo"], d["to_hi"])] if d["kind"] == "moved" else [])
                if any(overlap(lo, hi, box) for lo, hi in parts):
                    d["used"] = True
                    found.setdefault(end, []).append(d["kind"])
        if g["kind"] == "moved":
            ok_kind = "moved" in found.get("from", []) and "moved" in found.get("to", [])
            seen = bool(found.get("from")) and bool(found.get("to"))
        else:
            ok_kind = g["kind"] in found.get("from", [])
            seen = bool(found.get("from"))
        observable = all(seen_m2(box) > 0.05 for _, box in ends) if g["kind"] != "added" else seen_m2(g["box"]) > 0.05
        rows.append({"real": g["kind"], "what": g["what"], "observable": observable, "found": seen, "kind_right": ok_kind,
                     "reported_as": sorted({k for v in found.values() for k in v})})
    false = [d for d in det if not d["used"]]
    obs = [r for r in rows if r["observable"]]
    out = {"real_changes": len(rows), "observable": len(obs), "found": sum(r["found"] for r in rows),
           "found_of_observable": sum(r["found"] for r in obs),
           "right_kind_of_observable": sum(r["kind_right"] for r in obs),
           "found_with_right_kind": sum(r["kind_right"] for r in rows),
           "reported": len(det), "false_alarms": len(false),
           "false_alarm_m2": round(sum(d["size_m2"] for d in false), 2),
           "false_alarm_list": [{"kind": d["kind"], "lo": d["lo"].round(2).tolist(), "hi": d["hi"].round(2).tolist(),
                                 "size_m2": d["size_m2"]} for d in false],
           "changes": rows,
           "old_confirmed_pct": upd["old_confirmed_pct"], "result_m2": upd["result_m2"]}
    (a.update / "change_eval.json").write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
