"""Score a session's colour against ground-truth views it was not built from (render_views.py).

For each view in RUN/eval_views (true image + T_world_optical), the session's textured mesh and its
coloured map points are rendered from the same pose (estimate frame = world via ``dt_sim eval``'s
alignment) and compared with the true image:

- ``coverage_pct``: share of the view's surface pixels that got camera colour (not left grey);
- ``psnr_db``: colour agreement over covered pixels, after one brightness factor per view;
- ``psnr_all_db``: the same over all surface pixels, uncoloured ones counted as grey;
- ``detail``: Laplacian variance over covered pixels (the true image's is the target);
- ``points_coloured_pct``: share of map points the colour step reached (map_rgb.laz).
"""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
from dt_pipeline.geometry import inv
from dt_pipeline.io import read_laz

from .run import RunDir

UNSEEN = 128  # texture.fill_atlas / GpuColourer value for texels nothing saw


def load_views(run: RunDir):
    d = run.root / "eval_views"
    rows = np.loadtxt(d / "poses.csv", delimiter=",", ndmin=2)
    for r in rows:
        k = int(r[0])
        img = cv2.imread(str(d / f"{k:03d}.png"), cv2.IMREAD_COLOR)
        if img is not None:
            yield k, r[1:].reshape(4, 4), img


def world_from_estimate(run: RunDir, variant: str) -> np.ndarray:
    """T_world_estimate from ``dt_sim eval`` (trajectory alignment refined on the true surfaces)."""
    ev = json.loads((run.root / f"eval_{variant}.json").read_text())
    T = np.array(ev["T_world_estimate_aligned"])
    if "map_surface" in ev and "T_world_map" in ev["map_surface"]:
        T = np.array(ev["map_surface"]["T_world_map"]) @ T
    return T


def _psnr(pred, real, mask):
    if mask.sum() < 500:
        return float("nan"), 1.0
    p, r = pred[mask].astype(np.float32), real[mask].astype(np.float32)
    ok = (r.mean(1) > 12) & (r.mean(1) < 243)
    g = float(np.median(r[ok].mean(1) / np.maximum(p[ok].mean(1), 1))) if ok.any() else 1.0
    mse = ((np.clip(p * g, 0, 255) - r) ** 2).mean()
    return float(10 * np.log10(255 ** 2 / max(mse, 1e-6))), g


def _detail(img, mask):
    lap = cv2.Laplacian(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cv2.CV_32F)
    m = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    return float(lap[m].var()) if m.sum() > 500 else float("nan")


def colour_eval(run: RunDir, session: Path, variant: str = "room", out_name: str = "colour_eval") -> dict:
    session = Path(session)
    T_world_est = world_from_estimate(run, variant)
    T_est_world = inv(T_world_est)
    sim = run.load_rig()
    K = sim.camera.K
    tex = o3d.io.read_triangle_mesh(str(session / "products/textured/mesh.obj"), True)
    atlas = np.asarray(tex.textures[0])[..., ::-1].copy()  # BGR
    uvs = np.asarray(tex.triangle_uvs).reshape(-1, 3, 2)
    side = atlas.shape[0]
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(tex))
    xyz, attrs = read_laz(session / "products/map_rgb.laz")
    rgb = attrs.get("rgb")
    pts_coloured = float(100 * np.mean(np.any(rgb != UNSEEN, axis=1))) if rgb is not None else float("nan")

    rows, shots = [], []
    for k, T_wc, real in load_views(run):
        h, w = real.shape[:2]
        T_ec = T_est_world @ T_wc
        rays = scene.create_rays_pinhole(o3d.core.Tensor(K), o3d.core.Tensor(inv(T_ec)), w, h)
        ans = scene.cast_rays(rays)
        ids, bary = ans["primitive_ids"].numpy(), ans["primitive_uvs"].numpy()
        mask = ids != scene.INVALID_ID
        if mask.mean() < 0.5:
            continue
        I = ids[mask].astype(np.int64)
        b = np.column_stack([1 - bary[mask].sum(1), bary[mask]])
        uv = (uvs[I] * b[..., None]).sum(1)
        mx, my = np.zeros((h, w), np.float32), np.zeros((h, w), np.float32)
        mx[mask], my[mask] = uv[:, 0] * side - 0.5, (1 - uv[:, 1]) * side - 0.5
        img = cv2.remap(atlas, mx, my, cv2.INTER_LINEAR)
        near = cv2.remap(atlas, mx, my, cv2.INTER_NEAREST)
        img[~mask] = 0
        covered = mask & ~np.all(near == UNSEEN, axis=2)
        p_cov, g = _psnr(img, real, covered)
        p_all, _ = _psnr(img, real, mask)
        rows.append({"view": k, "surface_pct": round(100 * float(mask.mean()), 1),
                     "coverage_pct": round(100 * float(covered.sum() / mask.sum()), 1),
                     "psnr_db": round(p_cov, 2), "psnr_all_db": round(p_all, 2),
                     "detail": round(_detail(img, covered), 1), "detail_true": round(_detail(real, covered), 1)})
        if len(shots) < 6 and k % 6 == 0:
            shots.append(np.hstack([real, np.clip(img * g, 0, 255).astype(np.uint8)]))
    if not rows:
        raise ValueError("no evaluation view saw the mesh; check eval_views and the alignment")

    def mean(key):
        v = np.array([r[key] for r in rows], float)
        return round(float(np.nanmean(v)), 2)

    def med(key):
        v = np.array([r[key] for r in rows], float)
        return round(float(np.nanmedian(v)), 1)

    result = {"session": str(session), "views": len(rows), "coverage_pct": mean("coverage_pct"),
              "psnr_db": mean("psnr_db"), "psnr_all_db": mean("psnr_all_db"), "detail": med("detail"),
              "detail_true": med("detail_true"), "points_coloured_pct": round(pts_coloured, 1),
              "per_view": rows}
    out = session / "products" / f"{out_name}.json"
    out.write_text(json.dumps(result, indent=2))
    if shots:
        sheet = np.vstack(shots)
        cv2.imwrite(str(out.with_suffix(".jpg")),
                    cv2.resize(sheet, (1600, int(1600 * sheet.shape[0] / sheet.shape[1]))),
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
    return result
