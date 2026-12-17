"""A site: one master twin that every new walk of the site updates.

    dtp site init SITE SESSION     version 1 is SESSION's twin; its map frame becomes the site frame
    dtp site add  SITE SESSION     merge SESSION into the latest version -> the next version
    dtp site list SITE

Layout::

    SITE/site.json                 the versions, oldest first
    SITE/v001/, v002/, ...         each reads like a processed session, so the next ``dtp update``
                                   can use it as its base:
        rig.yaml, bag              the walk's rig and recording (links)
        products/mesh.ply          the twin (``textured/`` holds its atlas)
        products/map.laz           the walk's map in the site frame (aligns the next walk)
        products/map_loose.laz     every walk's returns so far, 2 cm voxels (where the twin was seen)
        products/traj_lidar.tum    the walk's trajectory in the site frame, localised on the twin
        products/cache             -> the walk's scan cache (sensor frame, shared, not copied)
        products/self_votes.npz    the twin checked against its walks (which surfaces are solid)
        products/update.json/.npz  (v002 on) what this walk changed in the previous version

Each version keeps the triangles of the previous one that did not change (same order), so
self-consistency evidence carries forward: a surface confirmed by walk 1 and not seen by walk 2
can still be judged by walk 3.
"""

from __future__ import annotations

import json
import logging
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from .session import Session

log = logging.getLogger(__name__)

LINK_PRODUCTS = ("mesh.ply", "textured", "map.laz", "map_loose.laz", "traj_lidar.tum", "cache", "self_votes.npz")


def _load(site: Path) -> dict:
    p = site / "site.json"
    if not p.exists():
        raise FileNotFoundError(f"{p} missing; run `dtp site init` first")
    return json.loads(p.read_text())


def _save(site: Path, meta: dict) -> None:
    tmp = site / "site.json.tmp"
    tmp.write_text(json.dumps(meta, indent=2))
    os.replace(tmp, site / "site.json")


def _now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _walk_info(s: Session) -> dict:
    tum = np.loadtxt(s.traj_path, ndmin=2)
    return {"session": str(s.path), "walk_start": float(tum[0, 0]), "walk_s": round(float(tum[-1, 0] - tum[0, 0]), 1)}


def _link_walk(v: Path, session: Session) -> None:
    """The walk's rig and recording, so the version can be textured from its camera images."""
    for name in ("rig.yaml", "bag"):
        src, dst = session.path / name, v / name
        if src.exists() and not dst.exists() and not dst.is_symlink():
            dst.symlink_to(src)


def init(site: Path, session: Session) -> dict:
    site = Path(site).expanduser().resolve()
    if (site / "site.json").exists():
        raise FileExistsError(f"{site} already holds a site")
    v = site / "v001"
    (v / "products").mkdir(parents=True)
    for name in LINK_PRODUCTS:
        src = session.products / name
        if src.exists():
            (v / "products" / name).symlink_to(src)
    _link_walk(v, session)
    meta = {"frame": "v001", "versions": [{"version": 1, "dir": "v001", "created": _now(), **_walk_info(session)}]}
    _save(site, meta)
    log.info("site: %s started from %s", site, session.path)
    return meta


def _transform_tum(src: Path, dst: Path, T: np.ndarray, loc_t: np.ndarray, loc_x: np.ndarray) -> None:
    """Poses moved into the site frame: per-scan correction (nearest in time) after the global T."""
    from scipy.spatial.transform import Rotation

    from .update import _small_T

    tum = np.loadtxt(src, ndmin=2)
    R = Rotation.from_quat(tum[:, 4:8]).as_matrix()
    out = np.empty_like(tum)
    out[:, 0] = tum[:, 0]
    k = np.clip(np.searchsorted(loc_t, tum[:, 0]), 0, max(len(loc_t) - 1, 0))
    for i in range(len(tum)):
        C = _small_T(loc_x[k[i]]) @ T if len(loc_t) else T
        out[i, 1:4] = C[:3, :3] @ tum[i, 1:4] + C[:3, 3]
        out[i, 4:8] = Rotation.from_matrix(C[:3, :3] @ R[i]).as_quat()
    np.savetxt(dst, out, fmt="%.9f")


def _voxel(xyz: np.ndarray, size: float) -> np.ndarray:
    key = np.floor(xyz / size).astype(np.int64)
    _, first = np.unique(key, axis=0, return_index=True)
    return xyz[np.sort(first)]


def _self_votes(v: Session, every: int, rays_per_scan: int, block: float, min_range: float, max_range: float):
    """This version's own walk cast against its own mesh (what ``dtp update`` would cache lazily)."""
    import open3d as o3d

    from . import steps
    from .update import cast_votes

    m = o3d.io.read_triangle_mesh(str(v.products / "mesh.ply"))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    tr = steps.load_traj(v)
    own = ((ws.stamp, ws.origin, ws.xyz) for ws in
           steps.cached_world_scans(v, tr, every=every, min_range=min_range, max_range=max_range))
    return cast_votes(scene, len(m.triangles), own, rays_per_scan=rays_per_scan, block=block)


def add(site: Path, session: Session, *, every: int = 2, rays_per_scan: int = 6000, block: float = 0.25,
        min_range: float = 0.8, max_range: float = 30.0) -> dict:
    from . import update as update_mod
    from .io import read_laz, write_laz

    site = Path(site).expanduser().resolve()
    meta = _load(site)
    prev = Session(site / meta["versions"][-1]["dir"])
    n = meta["versions"][-1]["version"] + 1
    v_dir = site / f"v{n:03d}"
    if v_dir.exists():
        raise FileExistsError(f"{v_dir} exists (an earlier add stopped half way?); remove it and retry")
    tmp = site / f".v{n:03d}.partial"
    if tmp.exists():
        import shutil
        shutil.rmtree(tmp)
    (tmp / "products").mkdir(parents=True)
    t0 = time.time()
    summary = update_mod.run(prev, session, tmp / "products", every=every, rays_per_scan=rays_per_scan,
                             block=block, min_range=min_range, max_range=max_range)
    t_update = time.time() - t0

    # the walk, moved into the site frame, becomes this version's own walk
    t1 = time.time()
    loc = np.load(tmp / "products" / "localise.npz")
    T = loc["T"]
    _transform_tum(session.traj_path, tmp / "products" / "traj_lidar.tum", T, loc["t"], loc["x"])
    (tmp / "products" / "cache").symlink_to(session.products / "cache")
    _link_walk(tmp, session)
    xyz, _ = read_laz(session.best_map())
    write_laz(tmp / "products" / "map.laz", xyz @ T[:3, :3].T + T[:3, 3])
    seen = [read_laz(prev.products / f)[0] for f in ("map.laz", "map_loose.laz") if (prev.products / f).exists()]
    write_laz(tmp / "products" / "map_loose.laz", _voxel(np.vstack(seen + [xyz @ T[:3, :3].T + T[:3, 3]]), 0.02))

    # self-consistency: this walk on the new mesh, plus what earlier walks said about kept triangles
    vt = Session(tmp)
    own = _self_votes(vt, every, rays_per_scan, block, min_range, max_range)
    confirm, through = own.confirm.astype(np.int64), own.through.astype(np.int64)
    pv = prev.products / "self_votes.npz"
    upd = np.load(tmp / "products" / "update.npz")
    if pv.exists() and "base_index" in upd:
        old = np.load(pv)
        bi = upd["base_index"]
        kept = bi >= 0
        if len(old["confirm"]) > bi.max(initial=-1):
            confirm[kept] += old["confirm"][bi[kept]]
            through[kept] += old["through"][bi[kept]]
    np.savez_compressed(tmp / "products" / "self_votes.npz", confirm=confirm, through=through,
                        n_tri=len(confirm))
    t_adopt = time.time() - t1

    os.replace(tmp, v_dir)
    entry = {"version": n, "dir": v_dir.name, "created": _now(), **_walk_info(session),
             "changes": len(summary["changes"]), "result_m2": summary["result_m2"],
             "old_confirmed_pct": summary["old_confirmed_pct"],
             "seconds": {"update": round(t_update, 1), "adopt": round(t_adopt, 1),
                         "total": round(time.time() - t0, 1)}}
    meta["versions"].append(entry)
    _save(site, meta)
    log.info("site: v%03d from %s, %d changes (%.0f s)", n, session.path, entry["changes"], time.time() - t0)
    return entry


def listing(site: Path) -> dict:
    return _load(Path(site).expanduser().resolve())


def _later_boxes(site: Path, versions: list, k: int, grow: float) -> np.ndarray:
    """(n, 2, 3) boxes of everything versions after ``k`` changed (both ends of a move), grown."""
    boxes = []
    for v in versions[k + 1:]:
        u = site / v["dir"] / "products" / "update.json"
        if not u.exists():
            continue
        for c in json.loads(u.read_text())["changes"]:
            boxes.append((c["lo"], c["hi"]))
            if c.get("to_lo"):
                boxes.append((c["to_lo"], c["to_hi"]))
    b = np.array(boxes, float).reshape(-1, 2, 3)
    b[:, 0] -= grow
    b[:, 1] += grow
    return b


def consolidate(site: Path, *, voxel: float = 0.02, min_weight: float = 3.0, fill_voxel: float | None = 0.05,
                self_zone: float = 0.8, max_range: float = 30.0, grow: float = 0.2, min_fragment: int = 2000,
                max_tile_voxels: int = 150_000_000) -> dict:
    """One TSDF of every walk so far, in the site frame -> SITE/<latest>/consolidated/mesh.ply.

    More walks put more returns on every surface: less noise, fewer holes. Returns an older walk
    made inside a box a later walk found changed are left out, so what is gone stays gone.
    """
    import torch

    from . import gpu, steps
    from .cache import ScanCache

    site = Path(site).expanduser().resolve()
    meta = _load(site)
    vs = meta["versions"]
    t0 = time.time()
    walks = []
    for k, v in enumerate(vs):
        s = Session(site / v["dir"])
        tr = steps.load_traj(s)
        walks.append((ScanCache(steps.cache_dir(s)), tr, gpu.GpuTrajectory(tr), _later_boxes(site, vs, k, grow)))
    dev = walks[-1][2].dev
    dropped = {"points": 0, "of": 0}

    def batches(every=1):
        for cache, tr, gt, boxes in walks:
            B = torch.as_tensor(boxes, dtype=torch.float32, device=dev) if len(boxes) else None
            for sel, st, pts in cache.batches(every=every):
                r = np.linalg.norm(pts[:, :3], axis=1)
                keep = (r >= self_zone) & (r <= max_range) & tr.covers(st)
                if not keep.any():
                    continue
                xyz, origin, inten = gpu.to_world(gt, st[keep], pts[keep])
                if B is not None:
                    inside = ((xyz[:, None, :] >= B[None, :, 0]) & (xyz[:, None, :] <= B[None, :, 1])).all(2).any(1)
                    if every == 1:
                        dropped["points"] += int(inside.sum())
                        dropped["of"] += len(xyz)
                    xyz, origin, inten = xyz[~inside], origin[~inside], inten[~inside]
                yield xyz, origin, inten

    sample = steps.torch_cat_cpu(xyz for xyz, _, _ in batches(every=20))
    m, removed, ntiles = steps._tsdf_mesh(batches, sample, dev, voxel, 3 * voxel, min_weight, min_fragment,
                                          max_tile_voxels)
    stats = {"walks": len(walks), "mesh_triangles_fine": len(m.triangles)}
    if fill_voxel:
        coarse, _, _ = steps._tsdf_mesh(batches, sample, dev, fill_voxel, 3 * fill_voxel, 2.0, min_fragment,
                                        max_tile_voxels)
        m, added = steps._fill_holes(m, coarse, 1.5 * fill_voxel)
        stats["fill_triangles"] = added
    stats |= {"mesh_triangles": len(m.triangles), "dropped_old_returns_pct":
              round(100 * dropped["points"] / max(dropped["of"], 1), 2), "seconds_fuse": round(time.time() - t0, 1)}
    return _publish_consolidated(site, meta, m, stats, t0)


def _texture_from_walks(walks: list[Session], mesh_path: Path, cell: int, chunk: int = 3_000_000):
    """Cells for every triangle of ``mesh_path``: from the newest walk's images, then, for what it
    did not see, from each older walk in turn. -> (cells, seen fraction per triangle, stats)."""
    import open3d as o3d

    from . import steps

    n = len(o3d.io.read_triangle_mesh(str(mesh_path)).triangles)
    cells = np.full((n, cell, cell, 3), 128, np.uint8)
    seen = np.zeros(n)
    st_all = []
    for w in walks:
        todo = np.flatnonzero(seen < 0.5)
        if len(todo) == 0:
            break
        t = time.time()
        for a in range(0, len(todo), chunk):
            idx = todo[a:a + chunk]
            c, st = steps.texture(w, cell=cell, subset=idx, align=False, mesh_path=mesh_path)
            if c.shape[1] != cell:
                raise RuntimeError(f"texture lowered the cell to {c.shape[1]}; use a smaller chunk")
            better = st["seen_per_triangle"] > seen[idx]
            cells[idx[better]] = c[better]
            seen[idx[better]] = st["seen_per_triangle"][better]
        st_all.append({"walk": str(w.path), "triangles": int(len(todo)), "seconds": round(time.time() - t, 1)})
    return cells, seen, st_all


def _publish_consolidated(site: Path, meta: dict, m, stats: dict, t0: float) -> dict:
    """The fused mesh, textured, as the next version (its own walk: the latest one)."""
    import open3d as o3d

    from .update import write_products

    vs = meta["versions"]
    for v in vs:  # versions made before the bag link existed
        _link_walk(site / v["dir"], Session(Path(v["session"])))
    last = site / vs[-1]["dir"]
    n = vs[-1]["version"] + 1
    tmp = site / f".v{n:03d}.partial"
    if tmp.exists():
        import shutil
        shutil.rmtree(tmp)
    (tmp / "products").mkdir(parents=True)
    for name in ("traj_lidar.tum", "cache", "map.laz", "map_loose.laz"):
        (tmp / "products" / name).symlink_to((last / "products" / name).resolve())
    for name in ("rig.yaml", "bag"):
        if (last / name).exists():
            (tmp / name).symlink_to((last / name).resolve())
    m.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(tmp / "products" / "mesh.ply"), m)

    t1 = time.time()
    cell = json.loads((last / "products" / "textured" / "texture.json").read_text())["cell"]
    walks = [Session(tmp)] + [Session(site / v["dir"]) for v in reversed(vs[:-1])]
    cells, seen, tex = _texture_from_walks(walks, tmp / "products" / "mesh.ply", cell)
    V, F = np.asarray(m.vertices), np.asarray(m.triangles)
    tri_rgb = cells.reshape(len(F), -1, 3).mean(1) / 255.0  # vertex colours (coarse tiles): mean of the cells
    cols, cnt = np.zeros((len(V), 3)), np.zeros(len(V))
    for k in range(3):
        np.add.at(cols, F[:, k], tri_rgb)
        np.add.at(cnt, F[:, k], 1)
    cols /= np.maximum(cnt, 1)[:, None]
    tri = V[F]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    summary = {"kind": "consolidated", "walks": stats["walks"], "new": vs[-1]["session"],
               "T_base_new": np.eye(4).tolist(), "changes": [], "fuse": stats, "texture": tex,
               "textured_pct": round(100 * float(area[seen > 0].sum() / area.sum()), 1),
               "result_m2": {"unseen": 0.0, "confirmed": round(float(area.sum()), 2), "changed": 0.0, "improved": 0.0},
               "old_confirmed_pct": 100.0, "old_removed_m2": 0.0, "walk_s": vs[-1].get("walk_s"),
               "seconds": {"fuse": stats["seconds_fuse"], "texture": round(time.time() - t1, 1)}}
    write_products(tmp / "products", V, F, cols, cells, cell, np.ones(len(F), np.uint8), np.zeros(len(F)), summary)

    t2 = time.time()  # self-consistency for the next update: the latest walk on the fused mesh
    own = _self_votes(Session(tmp), 2, 6000, 0.25, 0.8, 30.0)
    np.savez_compressed(tmp / "products" / "self_votes.npz", confirm=own.confirm, through=own.through,
                        n_tri=len(own.confirm))
    summary["seconds"]["self_votes"] = round(time.time() - t2, 1)
    summary["seconds"]["total"] = round(time.time() - t0, 1)
    (tmp / "products" / "update.json").write_text(json.dumps(summary, indent=2))
    v_dir = site / f"v{n:03d}"
    os.replace(tmp, v_dir)
    entry = {"version": n, "dir": v_dir.name, "kind": "consolidated", "created": _now(),
             "session": vs[-1]["session"], "walk_start": vs[-1]["walk_start"], "walk_s": vs[-1]["walk_s"],
             "walks": stats["walks"], "changes": 0, "result_m2": summary["result_m2"],
             "textured_pct": summary["textured_pct"], "seconds": summary["seconds"]}
    meta["versions"].append(entry)
    _save(site, meta)
    log.info("site: v%03d = %d walks fused (%.0f s)", n, stats["walks"], time.time() - t0)
    return entry
