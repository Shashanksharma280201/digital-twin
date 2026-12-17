"""Update a twin with a new walk: keep what is still there, replace what changed, fill holes.

Every new LiDAR return is a ray from the sensor to a surface. Cast against the existing mesh:

  the ray ends at the old surface          -> that surface is CONFIRMED (still there)
  the ray passes through the old surface   -> that surface is gone (REMOVED or moved away)
  the ray ends in front of the old surface -> something new stands there (ADDED)

Old surfaces no ray reached are UNSEEN this walk: kept as they were, with their old date. This is
what a plain map-vs-map difference cannot tell apart: "not there any more" vs "not looked at".

Changed regions are rebuilt from the new walk's mesh (``changed``); surfaces the old twin never had
are added from it (``improved``); everything else keeps the old geometry and texture. Each triangle
of the result carries its status and the time in the new walk when it was seen, so a viewer can
replay the update as the robot walks.
"""

from __future__ import annotations

import json
import logging
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

log = logging.getLogger(__name__)

KEPT_UNSEEN, KEPT_CONFIRMED, CHANGED, IMPROVED = 0, 1, 2, 3
STATUS_NAMES = ["unseen", "confirmed", "changed", "improved"]


@dataclass
class Votes:
    """Per old-triangle ray votes and the new returns that stand in front of old surfaces."""
    confirm: np.ndarray
    through: np.ndarray
    t_confirm: np.ndarray  # first new-walk time a ray confirmed the triangle (inf: never)
    t_through: np.ndarray
    added_xyz: list = field(default_factory=list)
    added_t: list = field(default_factory=list)
    block_t: dict = field(default_factory=dict)  # block key -> first time a new return landed in it
    confirm_block: dict = field(default_factory=dict)  # block key -> [confirming returns, first time]
    rays: int = 0


def block_keys(xyz: np.ndarray, size: float) -> np.ndarray:
    ijk = np.floor(xyz / size).astype(np.int64) + (1 << 20)
    return (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]


def cast_votes(scene, n_tri: int, scans, *, tol: float = 0.03, tol_rel: float = 0.005, through_margin: float = 0.07,
               min_incidence: float = 0.15, rays_per_scan: int = 6000, block: float = 0.25, seed: int = 0) -> Votes:
    """Cast every (subsampled) new return against the old mesh and count votes per old triangle.

    ``scans`` yields (stamp, origin (3,), points (N, 3)) already in the old twin's frame.
    """
    import open3d as o3d

    rng = np.random.default_rng(seed)
    v = Votes(np.zeros(n_tri, np.int32), np.zeros(n_tri, np.int32), np.full(n_tri, np.inf), np.full(n_tri, np.inf))
    for stamp, origin, pts in scans:
        if len(pts) > rays_per_scan:
            pts = pts[rng.choice(len(pts), rays_per_scan, replace=False)]
        d = pts - origin
        r = np.linalg.norm(d, axis=1)
        ok = r > 1e-3
        pts, d, r = pts[ok], d[ok] / r[ok, None], r[ok]
        rays = np.hstack([np.broadcast_to(origin, pts.shape), d]).astype(np.float32)
        ans = scene.cast_rays(o3d.core.Tensor(rays))
        t = ans["t_hit"].numpy().astype(np.float64)
        prim = ans["primitive_ids"].numpy().astype(np.int64)
        nrm = ans["primitive_normals"].numpy()
        hit = np.isfinite(t)
        tt = tol + tol_rel * r
        close = hit & (np.abs(t - r) <= tt)
        cos = np.abs((nrm * d).sum(1))
        through = hit & (t < r - np.maximum(through_margin, 1.5 * tt)) & (cos > min_incidence)
        front = hit & (t > r + tt)
        if close.any():
            v.confirm += np.bincount(prim[close], minlength=n_tri).astype(np.int32)
            np.minimum.at(v.t_confirm, prim[close], stamp)
            kb, cnt = np.unique(block_keys(pts[close], block), return_counts=True)
            for k, c in zip(kb.tolist(), cnt.tolist()):
                e = v.confirm_block.get(k)
                if e is None:
                    v.confirm_block[k] = [c, stamp]
                else:
                    e[0] += c
        if through.any():
            v.through += np.bincount(prim[through], minlength=n_tri).astype(np.int32)
            np.minimum.at(v.t_through, prim[through], stamp)
        if front.any():
            v.added_xyz.append(pts[front])
            v.added_t.append(np.full(int(front.sum()), stamp))
        for k in np.unique(block_keys(pts, block)):
            if k not in v.block_t:
                v.block_t[int(k)] = stamp
        v.rays += len(pts)
    return v


@dataclass
class Change:
    kind: str  # "added" | "removed" | "moved"
    lo: list
    hi: list
    size_m2: float
    t_detect: float
    to_lo: list | None = None
    to_hi: list | None = None

    def json(self):
        return {k: v for k, v in self.__dict__.items() if v is not None}


def _detect_time(first_times: np.ndarray, frac: float = 0.2) -> float:
    """When the robot had seen ``frac`` of the region: a change is called once enough of it is seen."""
    f = np.sort(first_times[np.isfinite(first_times)])
    return float(f[min(len(f) - 1, max(2, int(frac * len(f))))]) if len(f) else float("nan")


def _clusters(xyz: np.ndarray, eps: float, min_points: int) -> np.ndarray:
    import open3d as o3d

    if len(xyz) == 0:
        return np.zeros(0, int)
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
    return np.asarray(pc.cluster_dbscan(eps=eps, min_points=min_points))


def confirmed_times(cent: np.ndarray, v: Votes, block: float = 0.25, min_returns: int = 3, idx=None) -> np.ndarray:
    """Time each old triangle was confirmed: by a ray on the triangle itself or on its 25 cm block.

    Rays are subsampled, so a single 2 cm triangle is often not hit even when its surroundings
    were seen plainly; the block is the unit "still there" is judged on.
    """
    t = (v.t_confirm if idx is None else v.t_confirm[idx]).copy()
    keys = block_keys(cent, block)
    bt = np.array([(e[1] if (e := v.confirm_block.get(int(k))) and e[0] >= min_returns else np.inf) for k in keys])
    return np.minimum(t, bt)


def solid_patches(cent: np.ndarray, self_votes: Votes, pool: float = 0.1, min_confirm: int = 2,
                  max_through_frac: float = 0.2) -> np.ndarray:
    """Old triangles on patches the old walk's own rays confirmed and (almost) never passed through."""
    key = block_keys(cent, pool)
    uk, inv = np.unique(key, return_inverse=True)
    st = np.bincount(inv, weights=self_votes.through, minlength=len(uk))[inv]
    sc = np.bincount(inv, weights=self_votes.confirm, minlength=len(uk))[inv]
    return (sc >= min_confirm) & (st <= max_through_frac * (sc + st))


def find_changes(verts, faces, scene, v: Votes, *, support=None, solid=None, support_dist: float = 0.04, pool: float = 0.1,
                 min_through: int = 3, through_ratio: float = 2.0,
                 add_dist: float = 0.08, add_voxel: float = 0.05, add_min_hits: int = 3,
                 min_size_m2: float = 0.04, eps: float = 0.12, min_fill: float = 0.25,
                 min_extent: float = 0.2) -> tuple[np.ndarray, np.ndarray, list[Change], list]:
    """Removed triangle mask, added voxel centres and the change regions (clustered).

    ``support``: a KD-tree of the old walk's own returns (map + loose points). An old surface can
    only be removed if old returns supported it (not a hole-filling guess), and a new return is
    only added if the old walk saw nothing there (thin rebar, wires and tubes are in the old
    returns even where the mesh could not hold them).
    """
    import open3d as o3d

    tri = verts[faces]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    cent = tri.mean(1)
    # Rays are subsampled and triangles are 2 cm, so one triangle gets one or two votes: pool the
    # votes over ``pool`` cm neighbourhoods and decide there (a removed object loses whole patches)
    key = block_keys(cent, pool)
    uk, inv = np.unique(key, return_inverse=True)
    pt = np.bincount(inv, weights=v.through, minlength=len(uk))[inv]
    pc = np.bincount(inv, weights=v.confirm, minlength=len(uk))[inv]
    removed = (pt >= min_through) & (pt > through_ratio * pc)
    if solid is not None:
        # only surfaces the old walk itself held solidly can be removed: where its own rays pass
        # through its own mesh (drift between passes, slab edges, boards) "through" means nothing
        removed &= solid
    if support is not None and removed.any():
        d, _ = support.query(cent[removed], distance_upper_bound=support_dist)
        removed[np.flatnonzero(removed)[~np.isfinite(d)]] = False

    changes: list[Change] = []
    regions = []  # (kind, member xyz) for splicing
    lab = _clusters(cent[removed], eps, 3)
    rid = np.flatnonzero(removed)
    keep_removed = np.zeros(len(faces), bool)
    for c in range(lab.max() + 1 if len(lab) else 0):
        m = rid[lab == c]
        if area[m].sum() < min_size_m2:
            continue
        # a removed object loses most of the old surface inside its bounds; scattered through-votes
        # across a big box (drift between two passes of the old walk, grazing rays) do not
        lo, hi = cent[m].min(0) - 0.02, cent[m].max(0) + 0.02
        inside = np.all((cent >= lo) & (cent <= hi), axis=1)
        if area[m].sum() < min_fill * area[inside].sum():
            continue
        if np.sort(hi - lo)[1] < min_extent:  # a strip along an edge, not an object
            continue
        keep_removed[m] = True
        changes.append(Change("removed", cent[m].min(0).round(3).tolist(), cent[m].max(0).round(3).tolist(),
                              round(float(area[m].sum()), 3), _detect_time(v.t_through[m])))
        regions.append(("removed", cent[m]))

    added = np.zeros((0, 3))
    if v.added_xyz:
        p = np.vstack(v.added_xyz)
        t = np.concatenate(v.added_t)
        dist = scene.compute_distance(o3d.core.Tensor(p.astype(np.float32))).numpy()
        far = dist > add_dist
        if support is not None and far.any():
            d, _ = support.query(p[far], distance_upper_bound=add_dist)
            far[np.flatnonzero(far)[np.isfinite(d)]] = False
        p, t = p[far], t[far]
        if len(p):
            key = block_keys(p, add_voxel)
            uk, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
            good = cnt[inv] >= add_min_hits
            p, t, inv = p[good], t[good], inv[good]
            if len(p):
                # one point per voxel (its mean) with the voxel's first time
                _, inv2 = np.unique(inv, return_inverse=True)
                n = inv2.max() + 1
                cxyz = np.zeros((n, 3))
                np.add.at(cxyz, inv2, p)
                cxyz /= np.bincount(inv2, minlength=n)[:, None]
                ct = np.full(n, np.inf)
                np.minimum.at(ct, inv2, t)
                lab = _clusters(cxyz, eps, 4)
                keep = []
                for c in range(lab.max() + 1 if len(lab) else 0):
                    m = lab == c
                    size = m.sum() * add_voxel ** 2  # surface area seen, roughly
                    if size < min_size_m2:
                        continue
                    keep.append(np.flatnonzero(m))
                    changes.append(Change("added", cxyz[m].min(0).round(3).tolist(), cxyz[m].max(0).round(3).tolist(),
                                          round(float(size), 3), _detect_time(ct[m])))
                    regions.append(("added", cxyz[m]))
                if keep:
                    added = cxyz[np.concatenate(keep)]
    return keep_removed, added, pair_moves(changes, up_vector(verts, faces)), regions


def up_vector(verts, faces, window_deg: float = 2.0) -> np.ndarray:
    """Gravity "up" in the map frame: the normal direction with the most floor area (mode, not mean).

    SLAM map frames start at the sensor's tilt, so map z is not up.
    """
    t = verts[faces]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    ar = np.linalg.norm(n, axis=1) / 2
    n = n / np.maximum(2 * ar, 1e-12)[:, None]
    n *= np.where(n[:, 2] < 0, -1, 1)[:, None]
    keep = n[:, 2] > math.cos(math.radians(25))
    n, ar = n[keep], ar[keep]
    c = math.cos(math.radians(window_deg))
    best, up = -1.0, np.array([0, 0, 1.0])
    for tx in np.arange(-22, 22.5, 0.5):
        for ty in np.arange(-22, 22.5, 0.5):
            u = np.array([math.tan(math.radians(tx)), math.tan(math.radians(ty)), 1.0])
            u /= np.linalg.norm(u)
            sc = ar[n @ u > c].sum()
            if sc > best:
                best, up = sc, u
    for _ in range(5):
        sel = n @ up > c
        up = (n[sel] * ar[sel, None]).sum(0)
        up /= np.linalg.norm(up)
    return up


def _vertical(c: "Change", up, to=False):
    lo, hi = (c.to_lo, c.to_hi) if to else (c.lo, c.hi)
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    h = corners @ up
    return h.min(), h.max() - h.min()


def pair_moves(changes: list[Change], up=None, dim_tol: float = 0.3, min_size_m2: float = 0.15,
               max_floor_step: float = 0.4) -> list[Change]:
    """An object that disappeared in one place and appeared in another with the same footprint was moved.

    Footprints (x, y extents) must match, and both must stand at about the same height (same floor):
    a removed region is the old object's surface, an added one the part of the new object the walk
    saw, so areas differ too much to compare.
    """
    up = np.array([0, 0, 1.0]) if up is None else up
    rem = [c for c in changes if c.kind == "removed" and c.size_m2 >= min_size_m2]
    add = [c for c in changes if c.kind == "added" and c.size_m2 >= min_size_m2]
    used_r, used_a, out = set(), set(), []
    for i, r in enumerate(rem):
        dr = np.subtract(r.hi, r.lo)[:2]
        zr, _ = _vertical(r, up)
        best = None
        for j, a in enumerate(add):
            if j in used_a:
                continue
            za, _ = _vertical(a, up)
            if abs(za - zr) > max_floor_step:
                continue
            da = np.subtract(a.hi, a.lo)[:2]
            fit = np.abs(np.sort(dr) - np.sort(da)) / np.maximum(np.sort(dr), 0.2)
            if (fit < dim_tol).all():
                score = fit.sum()
                if best is None or score < best[0]:
                    best = (score, j)
        if best:
            a = add[best[1]]
            used_r.add(i)
            used_a.add(best[1])
            out.append(Change("moved", r.lo, r.hi, r.size_m2, max(r.t_detect, a.t_detect), a.lo, a.hi))
    out += [c for i, c in enumerate(rem) if i not in used_r]
    out += [c for j, c in enumerate(add) if j not in used_a]
    out += [c for c in changes if c.size_m2 < min_size_m2]
    return out


def _cells(atlas_png: Path, n_tri: int, cell: int) -> np.ndarray:
    """(n_tri, cell, cell, 3) view of a pipeline atlas (stored bottom row first, see build_tiles)."""
    from PIL import Image

    from .texture import atlas_layout

    Image.MAX_IMAGE_PIXELS = None
    side, rc = atlas_layout(n_tri, cell)
    a = np.ascontiguousarray(np.asarray(Image.open(atlas_png).convert("RGB"))[::-1])
    nc = side // cell
    return a.reshape(nc, cell, nc, cell, 3).swapaxes(1, 2), rc


def splice(base_mesh, new_mesh, T_base_new, base_atlas, new_atlas, base_cell, new_cell, regions, votes: Votes,
           *, block: float = 0.25, dilate: int = 1, improve_dist: float = 0.06, improve_min_m2: float = 0.1):
    """Merged mesh (verts, faces, colours), per-triangle cell images, status, first-seen time and,
    per output triangle, the base triangle it was kept from (-1 for triangles of the new walk)."""
    import open3d as o3d

    bv, bf = np.asarray(base_mesh.vertices), np.asarray(base_mesh.triangles)
    bc = np.asarray(base_mesh.vertex_colors)
    nv = np.asarray(new_mesh.vertices) @ T_base_new[:3, :3].T + T_base_new[:3, 3]
    nf, nc = np.asarray(new_mesh.triangles), np.asarray(new_mesh.vertex_colors)

    # changed blocks: every block a change region touches, grown by ``dilate`` blocks
    changed = set()
    offsets = np.stack(np.meshgrid(*[np.arange(-dilate, dilate + 1)] * 3, indexing="ij"), -1).reshape(-1, 3)
    for _, pts in regions:
        ijk = np.unique(np.floor(pts / block).astype(np.int64), axis=0)
        changed.update(map(tuple, (ijk[:, None, :] + offsets[None]).reshape(-1, 3)))

    def in_changed(c):
        ijk = np.floor(c / block).astype(np.int64)
        return np.fromiter((tuple(x) in changed for x in ijk), bool, len(ijk))

    bcent, ncent = bv[bf].mean(1), nv[nf].mean(1)
    b_keep = ~in_changed(bcent)
    n_changed = in_changed(ncent)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(base_mesh))
    n_dist = scene.compute_distance(o3d.core.Tensor(ncent.astype(np.float32))).numpy()
    n_improve = ~n_changed & (n_dist > improve_dist)
    # new surface only as whole patches (a hole filled, a missed face): the walk's loose specks
    # would otherwise touch every tile, so every tile would change with every walk
    if n_improve.any() and improve_min_m2 > 0:
        idx = np.flatnonzero(n_improve)
        sub = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(nv), o3d.utility.Vector3iVector(nf[idx]))
        cl, _, ar = sub.cluster_connected_triangles()
        n_improve[idx[np.asarray(ar)[np.asarray(cl)] < improve_min_m2]] = False
    n_take = n_changed | n_improve

    # times: when a block first got a new return; a changed block waits for its region's detection
    def block_time(c, size):
        k = block_keys(c, size)
        return np.array([votes.block_t.get(int(x), np.inf) for x in k])

    b_idx, n_idx = np.flatnonzero(b_keep), np.flatnonzero(n_take)
    t_conf = confirmed_times(bcent[b_idx], votes, block, idx=b_idx)
    status = np.concatenate([np.where(np.isfinite(t_conf), KEPT_CONFIRMED, KEPT_UNSEEN),
                             np.where(n_changed[n_idx], CHANGED, IMPROVED)]).astype(np.uint8)
    t_seen = np.concatenate([t_conf, block_time(ncent[n_idx], block)])

    # the old vertex list stays exactly as it was (same indices), so parts that did not change
    # produce byte-identical tiles and browsers keep their cached copies; new vertices go after it
    nused, ninv = np.unique(nf[n_idx].ravel(), return_inverse=True)
    faces = np.vstack([bf[b_idx], ninv.reshape(-1, 3) + len(bv)])
    verts = np.vstack([bv, nv[nused]])
    cols = np.vstack([bc if len(bc) else np.full((len(bv), 3), 0.5),
                      nc[nused] if len(nc) else np.full((len(nused), 3), 0.5)])

    bcells, brc = _cells(base_atlas, len(bf), base_cell)
    cb = bcells[brc[b_idx, 0], brc[b_idx, 1]]
    if callable(new_atlas):  # the new walk was not textured: texture just the triangles taken
        cn = new_atlas(n_idx)
    else:
        ncells, nrc = _cells(new_atlas, len(nf), new_cell)
        cn = ncells[nrc[n_idx, 0], nrc[n_idx, 1]]
    if new_cell != base_cell:  # nearest resample to the base cell size
        s = np.round(np.arange(base_cell) * (new_cell - 1) / max(base_cell - 1, 1)).astype(int)
        cn = cn[:, s][:, :, s]
    cells = np.concatenate([cb, cn])
    base_index = np.concatenate([b_idx, np.full(len(n_idx), -1)]).astype(np.int64)
    return verts, faces, cols, cells, status, t_seen, base_index


def write_products(out: Path, verts, faces, cols, cells, cell: int, status, t_seen, extra: dict,
                   base_index: np.ndarray | None = None):
    """A products/ folder the web tiler (and the viewers) read like any processed session."""
    import open3d as o3d
    from PIL import Image

    from .texture import atlas_layout

    (out / "textured").mkdir(parents=True, exist_ok=True)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces.astype(np.int32)))
    # Open3D truncates colours to 8 bit when writing PLY: nudge by under half a step so values that
    # came from 8 bit survive exactly (else re-saved colours drift and unchanged tiles look changed)
    m.vertex_colors = o3d.utility.Vector3dVector(np.clip(np.round(cols * 255) / 255 + 0.4 / 255, 0, 1))
    m.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(out / "mesh.ply"), m)
    side, rc = atlas_layout(len(faces), cell)
    nc = side // cell
    grid = np.full((nc, nc, cell, cell, 3), 128, np.uint8)
    grid[rc[:, 0], rc[:, 1]] = cells
    atlas = grid.swapaxes(1, 2).reshape(side, side, 3)
    Image.fromarray(np.ascontiguousarray(atlas[::-1])).save(out / "textured" / "mesh_0.png", compress_level=1)
    (out / "textured" / "texture.json").write_text(json.dumps({"cell": cell, "atlas": side, "source": "dtp update"}))
    more = {} if base_index is None else {"base_index": base_index.astype(np.int32)}
    np.savez_compressed(out / "update.npz", status=status, t_seen=t_seen.astype(np.float32), **more)
    (out / "update.json").write_text(json.dumps(extra, indent=2))


def _skew_solve(p, n, r, w, damp):
    """Small-motion point-to-plane step: x = (rotation vector, translation) minimising sum w (J x + r)^2."""
    J = np.hstack([np.cross(p, n), n])
    A = (J * w[:, None]).T @ J + damp * np.eye(6)
    b = -(J * w[:, None]).T @ r
    return np.linalg.solve(A, b)


def _small_T(x):
    from scipy.spatial.transform import Rotation
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
    T[:3, 3] = x[3:]
    return T


def localise_scan(kd, ref_xyz, ref_nrm, pts, *, iters: int = 5, max_dist: float = 0.25, huber: float = 0.03,
                  n_pts: int = 3000, rng=None) -> np.ndarray:
    """Correction (4x4) that fits one scan onto the old twin's surface (point-to-plane, robust).

    What a robot does on a known site: localise every scan against the prior map. Changed objects are
    outliers to it (Huber weights, distance gate), so they do not pull the fit.
    """
    rng = rng or np.random.default_rng(0)
    if len(pts) > n_pts:
        pts = pts[rng.choice(len(pts), n_pts, replace=False)]
    T = np.eye(4)
    q = pts.copy()
    for _ in range(iters):
        d, i = kd.query(q, distance_upper_bound=max_dist)
        ok = np.isfinite(d)
        if ok.sum() < 200:
            break
        n = ref_nrm[i[ok]]
        r = ((q[ok] - ref_xyz[i[ok]]) * n).sum(1)
        w = np.where(np.abs(r) <= huber, 1.0, huber / np.maximum(np.abs(r), 1e-9))
        x = _skew_solve(q[ok], n, r, w, damp=1e-3 * ok.sum())
        dT = _small_T(x)
        T = dT @ T
        q = q @ dT[:3, :3].T + dT[:3, 3]
        if np.linalg.norm(x) < 1e-4:
            break
    return T


def localise_walk(kd, ref_xyz, ref_nrm, scans, *, smooth_s: float = 2.0, max_shift: float = 0.3,
                  max_rot_deg: float = 3.0):
    """Per-scan corrections over a whole walk, smoothed in time (median), as {stamp: 4x4}."""
    from scipy.ndimage import median_filter
    from scipy.spatial.transform import Rotation

    stamps, xs = [], []
    rng = np.random.default_rng(0)
    for stamp, origin, pts in scans:
        T = localise_scan(kd, ref_xyz, ref_nrm, pts, rng=rng)
        x = np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])
        if np.linalg.norm(x[3:]) > max_shift or np.degrees(np.linalg.norm(x[:3])) > max_rot_deg:
            x = np.full(6, np.nan)  # a fit that jumps is not trusted; neighbours fill in
        stamps.append(stamp)
        xs.append(x)
    stamps, xs = np.array(stamps), np.array(xs)
    good = np.isfinite(xs).all(1)
    if good.sum() == 0:
        return stamps, np.zeros((len(stamps), 6))
    for k in range(6):  # fill rejected fits, then smooth
        xs[~good, k] = np.interp(stamps[~good], stamps[good], xs[good, k])
    dt = np.median(np.diff(stamps)) if len(stamps) > 1 else 0.1
    win = max(1, int(round(smooth_s / max(dt, 1e-3)))) | 1
    return stamps, median_filter(xs, size=(win, 1), mode="nearest")


def run(base, new, out: Path, *, every: int = 2, rays_per_scan: int = 6000, block: float = 0.25,
        min_range: float = 0.8, max_range: float = 30.0, align_texture: bool = False) -> dict:
    """``dtp update BASE NEW``: merge session NEW into BASE's twin, written to ``out``."""
    import open3d as o3d

    from . import steps

    t0 = time.time()
    res = steps.align(base, new)
    T = res.T_ref_src
    log.info("update: aligned new walk to the twin (fitness %.3f, rmse %.3f m)", res.fitness, res.rmse)

    bm = o3d.io.read_triangle_mesh(str(base.products / "mesh.ply"))
    nm = o3d.io.read_triangle_mesh(str(new.products / "mesh.ply"))
    bv, bf = np.asarray(bm.vertices), np.asarray(bm.triangles)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(bm))

    tr = steps.load_traj(new)
    t_start = float(tr.start)

    def scans():
        for ws in steps.cached_world_scans(new, tr, every=every, min_range=min_range, max_range=max_range):
            yield (ws.stamp - t_start, T[:3, :3] @ ws.origin + T[:3, 3], ws.xyz @ T[:3, :3].T + T[:3, 3])

    # localise every scan on the old twin: removes the two walks' relative drift, so the vote
    # tolerances can be tight enough for low objects (a stack of sheets is 18 cm)
    from scipy.spatial import cKDTree
    bm.compute_vertex_normals()
    bn = np.asarray(bm.vertex_normals)
    kd_ref = cKDTree(bv)
    t1 = time.time()
    loc_t, loc_x = localise_walk(kd_ref, bv, bn, scans())
    shift = np.linalg.norm(loc_x[:, 3:], axis=1)
    log.info("update: per-scan localisation, correction median %.3f m, p95 %.3f m (%.0f s)",
             np.median(shift), np.percentile(shift, 95), time.time() - t1)

    def localised():
        for stamp, origin, pts in scans():
            k = int(np.clip(np.searchsorted(loc_t, stamp), 0, len(loc_t) - 1))
            C = _small_T(loc_x[k])
            yield stamp, C[:3, :3] @ origin + C[:3, 3], pts @ C[:3, :3].T + C[:3, 3]

    votes = cast_votes(scene, len(bf), localised(), rays_per_scan=rays_per_scan, block=block)
    t_cast = time.time() - t0
    from scipy.spatial import cKDTree

    from .io import read_laz
    sup = [read_laz(base.products / f)[0] for f in ("map.laz", "map_loose.laz") if (base.products / f).exists()]
    support = cKDTree(np.vstack(sup)) if sup else None
    # the old twin's self-consistency: its own walk cast against its own mesh, once per twin (cached)
    cache = base.products / "self_votes.npz"
    if cache.exists() and np.load(cache)["n_tri"] == len(bf):
        sv = np.load(cache)
        self_votes = Votes(sv["confirm"], sv["through"], np.full(len(bf), np.inf), np.full(len(bf), np.inf))
    else:
        t2 = time.time()
        btr = steps.load_traj(base)
        own = ((ws.stamp, ws.origin, ws.xyz) for ws in
               steps.cached_world_scans(base, btr, every=every, min_range=min_range, max_range=max_range))
        self_votes = cast_votes(scene, len(bf), own, rays_per_scan=rays_per_scan, block=block)
        np.savez_compressed(cache, confirm=self_votes.confirm, through=self_votes.through, n_tri=len(bf))
        log.info("update: self-consistency of the old twin computed (%.0f s), cached", time.time() - t2)
    solid = solid_patches(bv[bf].mean(1), self_votes)
    removed, added, changes, regions = find_changes(bv, bf, scene, votes, support=support, solid=solid)
    out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out / "votes.npz", confirm=votes.confirm, through=votes.through, removed=removed)
    # the new walk in the twin's frame: global alignment, then the per-scan correction (bag time)
    np.savez_compressed(out / "localise.npz", T=T, t=loc_t + t_start, x=loc_x)
    bcell = json.loads((base.products / "textured" / "texture.json").read_text())["cell"]
    tex_stats = {}
    if (new.products / "textured" / "mesh_0.png").exists():
        new_atlas = new.products / "textured" / "mesh_0.png"
        ncell = json.loads((new.products / "textured" / "texture.json").read_text())["cell"]
    else:  # incremental: texture only the new walk's triangles that go into the twin
        ncell = bcell

        def new_atlas(idx):
            t = time.time()
            if len(idx) == 0:
                return np.zeros((0, bcell, bcell, 3), np.uint8)
            # per-frame camera alignment: ~15 min a walk, no measurable gain on the sim (colour_eval
            # 18.66 vs 18.67 dB); worth it only where the poses are worse (align_texture=True)
            cells, st = steps.texture(new, cell=bcell, subset=idx, align=align_texture)
            tex_stats.update(triangles=int(len(idx)), seconds=round(time.time() - t, 1), aligned=align_texture,
                             texels_seen_pct=st.get("texels_seen_pct"), views_used=st.get("views_used"))
            return cells
    verts, faces, cols, cells, status, t_seen, base_index = splice(
        bm, nm, T, base.products / "textured" / "mesh_0.png", new_atlas,
        bcell, ncell, regions, votes, block=block)

    tri = verts[faces]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
    btri = bv[bf]
    barea = np.linalg.norm(np.cross(btri[:, 1] - btri[:, 0], btri[:, 2] - btri[:, 0]), axis=1) / 2
    summary = {
        "base": str(base.path), "new": str(new.path), "T_base_new": T.round(9).tolist(),
        "align_fitness": round(res.fitness, 4), "align_rmse_m": round(res.rmse, 4),
        "rays": votes.rays,
        "scan_correction_m": {"median": round(float(np.median(shift)), 4), "p95": round(float(np.percentile(shift, 95)), 4)}, "walk_s": round(float(tr.end - tr.start), 1),
        "old_surface_m2": round(float(barea.sum()), 1),
        "old_solid_pct": round(100 * float(barea[solid].sum() / barea.sum()), 1),
        "old_confirmed_pct": round(100 * float(barea[np.isfinite(confirmed_times(btri.mean(1), votes, block))].sum()
                                         / barea.sum()), 1),
        "old_removed_m2": round(float(barea[removed].sum()), 2),
        "result_m2": {STATUS_NAMES[s]: round(float(area[status == s].sum()), 2) for s in range(4)},
        "changes": [c.json() for c in sorted(changes, key=lambda c: c.t_detect)],
        "seconds": {"cast": round(t_cast, 1)},
    }
    if tex_stats:
        summary["texture_taken"] = tex_stats
        summary["seconds"]["texture"] = tex_stats["seconds"]
    write_products(out, verts, faces, cols, cells, bcell, status, t_seen, summary, base_index)
    summary["seconds"]["total"] = round(time.time() - t0, 1)
    (out / "update.json").write_text(json.dumps(summary, indent=2))
    log.info("update: %d changes, %.1f%% of the old surface confirmed -> %s", len(changes),
             summary["old_confirmed_pct"], out)
    return summary
