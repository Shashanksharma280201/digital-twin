#!/usr/bin/env python3
"""Textured twin (products/mesh.ply + textured/mesh_0.png) -> 3D Tiles for the browser.

Runs on the processing server. The browser then downloads only the tiles it needs for the
current view, at the detail the view needs, instead of the whole 600 MB model.

Levels (REPLACE refinement):
  root  whole site, 12 cm vertex clustering, baked texture   (always loaded, ~7 MB)
  mid   MID x MID m columns, 5 cm clustering, baked texture (loaded at medium range)
  leaf  LEAF x LEAF m columns, full mesh, image texture      (loaded close up)
Each tile's geometricError is its triangle size, so the viewer switches to finer tiles before
a coarse triangle covers more than its error target on screen.

Leaf textures reuse the pipeline's atlas cells: every triangle owns a cell x cell square, so a
tile's atlas is built by copying its triangles' cells, with no rebaking.

The tileset is in the twin's map frame (z up). glTF content is y up, as the format requires;
the renderer turns it back to z up.

    python3 tools/build_tiles.py ~/dt_data/sim/house/session/products ~/dt_data/sim/house/web/tiles
"""

from __future__ import annotations

import argparse
import io
import json
import math
import shutil
import struct
import sys
import time
from pathlib import Path

import numpy as np

# texture layout helpers from the pipeline (numpy only)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "pipeline"))
from dt_pipeline.texture import atlas_layout, texel_barycentrics  # noqa: E402


# --------------------------------------------------------------------------- glTF writing

def _pad4(b: bytes, fill: bytes = b"\0") -> bytes:
    return b + fill * ((4 - len(b) % 4) % 4)


def _zup_to_yup(p: np.ndarray) -> np.ndarray:
    return np.column_stack([p[:, 0], p[:, 2], -p[:, 1]])


class Glb:
    """Minimal glTF 2.0 binary writer: one mesh, one primitive, unlit material."""

    def __init__(self):
        self.bin = bytearray()
        self.views, self.accessors = [], []
        self.ext = {"KHR_materials_unlit"}

    def view(self, data: bytes, stride: int | None = None, target: int | None = None) -> int:
        off = len(self.bin)
        self.bin += _pad4(data)
        v = {"buffer": 0, "byteOffset": off, "byteLength": len(data)}
        if stride:
            v["byteStride"] = stride
        if target:
            v["target"] = target
        self.views.append(v)
        return len(self.views) - 1

    def accessor(self, view: int, ctype: int, count: int, typ: str, normalized=False, mn=None, mx=None) -> int:
        a = {"bufferView": view, "componentType": ctype, "count": int(count), "type": typ}
        if normalized:
            a["normalized"] = True
        if mn is not None:
            a["min"], a["max"] = [float(x) for x in mn], [float(x) for x in mx]
        self.accessors.append(a)
        return len(self.accessors) - 1

    def write(self, path: Path, attributes: dict, indices: int | None, node: dict,
              texture_jpeg: bytes | None = None) -> int:
        mat = {"pbrMetallicRoughness": {"baseColorFactor": [1, 1, 1, 1], "metallicFactor": 0, "roughnessFactor": 1},
               "extensions": {"KHR_materials_unlit": {}}, "doubleSided": True}
        g = {"asset": {"version": "2.0", "generator": "dt build_tiles"},
             "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [dict(node, mesh=0)],
             "meshes": [{"primitives": [{"attributes": attributes, "material": 0, "mode": 4}]}],
             "materials": [mat]}
        if indices is not None:
            g["meshes"][0]["primitives"][0]["indices"] = indices
        if texture_jpeg is not None:
            iv = self.view(texture_jpeg)
            g["images"] = [{"bufferView": iv, "mimeType": "image/jpeg"}]
            # no mipmaps: cells are only cell x cell texels, mip levels would mix neighbours
            g["samplers"] = [{"magFilter": 9729, "minFilter": 9729, "wrapS": 33071, "wrapT": 33071}]
            g["textures"] = [{"sampler": 0, "source": 0}]
            mat["pbrMetallicRoughness"]["baseColorTexture"] = {"index": 0}
        g["bufferViews"], g["accessors"] = self.views, self.accessors
        g["buffers"] = [{"byteLength": len(self.bin)}]
        g["extensionsUsed"] = sorted(self.ext)
        if "KHR_mesh_quantization" in self.ext:
            g["extensionsRequired"] = ["KHR_mesh_quantization"]
        js = _pad4(json.dumps(g, separators=(",", ":")).encode(), b" ")
        bn = bytes(self.bin)
        out = struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(bn))
        out += struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(bn), 0x004E4942) + bn
        path.write_bytes(out)
        return len(out)


def _quantized_positions(g: Glb, p_yup: np.ndarray):
    """uint16 positions + node transform that maps them back to metres (KHR_mesh_quantization)."""
    lo, hi = p_yup.min(0), p_yup.max(0)
    scale = np.maximum(hi - lo, 1e-6) / 65535.0
    q = np.round((p_yup - lo) / scale).astype(np.uint16)
    q4 = np.zeros((len(q), 4), np.uint16)
    q4[:, :3] = q
    g.ext.add("KHR_mesh_quantization")
    acc = g.accessor(g.view(q4.tobytes(), stride=8, target=34962), 5123, len(q), "VEC3",
                     mn=q.min(0), mx=q.max(0))
    return acc, {"translation": lo.tolist(), "scale": scale.tolist()}


def write_coloured(path: Path, verts: np.ndarray, faces: np.ndarray, rgb: np.ndarray) -> int:
    g = Glb()
    pos, node = _quantized_positions(g, _zup_to_yup(verts))
    # glTF vertex colours are linear; 16 bit so dark sRGB values do not band
    c = rgb.astype(np.float64) / 255.0
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    rgba = np.full((len(verts), 4), 65535, np.uint16)
    rgba[:, :3] = np.round(lin * 65535)
    col = g.accessor(g.view(rgba.tobytes(), stride=8, target=34962), 5123, len(verts), "VEC4", normalized=True)
    idx = g.accessor(g.view(faces.astype(np.uint32).ravel().tobytes(), target=34963), 5125, faces.size, "SCALAR")
    return g.write(path, {"POSITION": pos, "COLOR_0": col}, idx, node)


def write_textured(path: Path, corners: np.ndarray, uv: np.ndarray, jpeg: bytes) -> int:
    """Unindexed triangles: every corner has its own UV (one atlas cell per triangle)."""
    g = Glb()
    pos, node = _quantized_positions(g, _zup_to_yup(corners))
    uvq = np.round(np.clip(uv, 0, 1) * 65535).astype(np.uint16)
    tc = g.accessor(g.view(uvq.tobytes(), stride=4, target=34962), 5123, len(uv), "VEC2", normalized=True)
    return g.write(path, {"POSITION": pos, "TEXCOORD_0": tc}, None, node, jpeg)


# --------------------------------------------------------------------------- tiling

def box(lo, hi) -> list:
    c, h = (np.asarray(lo) + hi) / 2, (np.asarray(hi) - lo) / 2
    h = np.maximum(h, 0.01)
    return [*c.tolist(), h[0], 0, 0, 0, h[1], 0, 0, 0, h[2]]


def column_keys(cent: np.ndarray, origin: np.ndarray, size: float) -> np.ndarray:
    ij = np.floor((cent[:, :2] - origin[:2]) / size).astype(np.int64)
    return ij


def cluster(verts, faces, voxel: float):
    """Even simplification: vertices merged per ``voxel`` cube, so every coarse triangle is about
    ``voxel`` across (quadric simplification leaves metre-long slivers on flat floors)."""
    import open3d as o3d
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces))
    m = m.simplify_vertex_clustering(voxel_size=voxel, contraction=o3d.geometry.SimplificationContraction.Average)
    m.remove_degenerate_triangles()
    m.remove_duplicated_triangles()
    m.remove_unreferenced_vertices()
    return np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)


def bake(sv, sf, src_v, src_f, src_cells, cell_src: int, cell_dst: int) -> np.ndarray:
    """Texture cells for a coarse mesh, sampled from the full mesh's cells: every texel takes the
    colour of the nearest full-resolution texel on the closest full-resolution surface."""
    import open3d as o3d
    off_d, bary_d = texel_barycentrics(cell_dst)
    off_s, bary_s = texel_barycentrics(cell_src)
    pts = np.einsum("tvi,bv->tbi", sv[sf].astype(np.float32), bary_d.astype(np.float32)).reshape(-1, 3)
    sc = o3d.t.geometry.RaycastingScene()
    sc.add_triangles(o3d.core.Tensor(src_v.astype(np.float32)), o3d.core.Tensor(src_f.astype(np.uint32)))
    r = sc.compute_closest_points(o3d.core.Tensor(pts))
    pid = r["primitive_ids"].numpy().astype(np.int64)
    uv = r["primitive_uvs"].numpy()
    b = np.column_stack([1 - uv.sum(1), uv[:, 0], uv[:, 1]]).astype(np.float32)
    k = np.empty(len(b), np.int64)
    for a in range(0, len(b), 1 << 20):  # nearest source texel, in barycentric terms
        k[a:a + (1 << 20)] = ((b[a:a + (1 << 20), None, :] - bary_s[None]) ** 2).sum(2).argmin(1)
    col = src_cells[pid, off_s[k, 0], off_s[k, 1]]
    nb = len(off_d)
    out = np.zeros((len(sf), cell_dst, cell_dst, 3), np.uint8)
    col = col.reshape(len(sf), nb, 3)
    out[:] = col.mean(1).astype(np.uint8)[:, None, None, :]  # unused corner of each cell: its mean
    out[:, off_d[:, 0], off_d[:, 1]] = col
    return out


def fill_unseen(tcells: np.ndarray, cell: int, cent: np.ndarray, k: int = 6) -> None:
    """Triangles no camera saw (every texel the atlas's 128 grey) take the mean colour of the
    nearest photographed triangles, in place: flat grey shards read as holes in the model."""
    from scipy.spatial import cKDTree
    off, _ = texel_barycentrics(cell)
    used = tcells[:, off[:, 0], off[:, 1]]
    grey = (used == 128).all(-1).all(-1)
    if not grey.any() or grey.all():
        return
    seen = np.flatnonzero(~grey)
    _, nn = cKDTree(cent[seen]).query(cent[grey], k=min(k, len(seen)))
    mean = used[seen].reshape(len(seen), -1, 3).mean(1)
    col = mean[nn.reshape(len(nn), -1)].mean(1).round().astype(np.uint8)
    tcells[grey] = col[:, None, None, :]
    print(f"{grey.mean() * 100:.1f}% of triangles had no camera colour: filled from their neighbours", flush=True)


def packed(corners: np.ndarray, tcells: np.ndarray, cell: int, q: int):
    """Corners (n*3, 3), per-corner UVs and the JPEG of a square image holding one cell per triangle."""
    n = len(tcells)
    ps = max(1, math.ceil(math.sqrt(n)))
    tside = ps * cell
    img = np.zeros((ps * ps, cell, cell, 3), np.uint8)
    img[:n] = tcells
    img = img.reshape(ps, ps, cell, cell, 3).swapaxes(1, 2).reshape(tside, tside, 3)
    k = np.arange(n)
    col0 = (k % ps) * cell + 1.0
    row0 = (k // ps) * cell + 1.0
    inner = cell - 2
    uv = np.stack([np.column_stack([col0, row0]), np.column_stack([col0 + inner, row0]),
                   np.column_stack([col0, row0 + inner])], 1).reshape(-1, 2) / tside
    return corners, uv, jpeg_bytes(img, q)


def sub_mesh(verts, faces):
    used, inv = np.unique(faces.ravel(), return_inverse=True)
    return verts[used], inv.reshape(-1, 3), used


def jpeg_bytes(img: np.ndarray, q: int) -> bytes:
    from PIL import Image
    b = io.BytesIO()
    Image.fromarray(img).save(b, "JPEG", quality=q, subsampling=0)  # 4:4:4: cells are 4 px
    return b.getvalue()


def level_transform(verts, faces, window_deg=2.0):
    """Rotation that makes the floors horizontal (map frames from SLAM start at the sensor's tilt).

    Votes over up-facing triangle normals for the direction with the most floor area within
    ``window_deg``: the mode, not the mean, so bent or drifted floors do not pull it.
    A real robot should level the map with its IMU's gravity instead.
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
            s = ar[n @ u > c].sum()
            if s > best:
                best, up = s, u
    for _ in range(5):
        sel = n @ up > c
        up = (n[sel] * ar[sel, None]).sum(0)
        up /= np.linalg.norm(up)
    # smallest rotation taking ``up`` to +z
    z = np.array([0, 0, 1.0])
    axis = np.cross(up, z)
    s, cth = np.linalg.norm(axis), float(up @ z)
    T = np.eye(4)
    if s > 1e-9:
        k = axis / s
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        T[:3, :3] = np.eye(3) + s * K + (1 - cth) * K @ K
    print(f"map tilt {math.degrees(math.acos(cth)):.2f} deg (levelled for display)", flush=True)
    return T


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("products", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--leaf", type=float, default=4.0, help="leaf column size, m")
    ap.add_argument("--mid", type=float, default=8.0, help="mid column size, m")
    ap.add_argument("--root-voxel", type=float, default=0.12, help="root tile: triangle size, m (textured)")
    ap.add_argument("--root-cell", type=int, default=4, help="root tile: texels per triangle cell")
    ap.add_argument("--mid-voxel", type=float, default=0.05, help="mid tiles: triangle size, m (textured)")
    ap.add_argument("--mid-cell", type=int, default=6, help="mid tiles: texels per triangle cell")
    ap.add_argument("--jpeg", type=int, default=88)
    ap.add_argument("--level-from", type=Path, default=None,
                    help="meta.json of an earlier build: reuse its levelling and floor (versions of one site)")
    a = ap.parse_args()

    import open3d as o3d
    from PIL import Image
    Image.MAX_IMAGE_PIXELS = None

    t0 = time.time()
    m = o3d.io.read_triangle_mesh(str(a.products / "mesh.ply"))
    verts, faces = np.asarray(m.vertices), np.asarray(m.triangles).astype(np.int64)
    tex = json.loads((a.products / "textured" / "texture.json").read_text())
    cell = int(tex["cell"])
    side, rc = atlas_layout(len(faces), cell)
    # Open3D's OBJ writer stores the atlas bottom row first (the OBJ's v-up UVs match that), so
    # flip it back to the layout's row order: triangle 0's cell at the top left
    atlas = np.ascontiguousarray(np.asarray(Image.open(a.products / "textured" / "mesh_0.png").convert("RGB"))[::-1])
    assert atlas.shape[0] == side, (atlas.shape, side)
    ncell = side // cell
    used = np.zeros((cell, cell), bool)
    off, _ = texel_barycentrics(cell)
    used[off[:, 0], off[:, 1]] = True
    probe = atlas[:min(side, 400), :min(side, 400)].reshape(-1, cell, min(side, 400) // cell, cell, 3)
    grey = (np.abs(probe.astype(int) - 128).sum(-1) < 6).mean((0, 2))
    assert grey[~used].mean() > 0.9, f"atlas orientation check failed: {grey.round(2)}" 
    cells = atlas.reshape(ncell, cell, ncell, cell, 3).swapaxes(1, 2)  # view: (row, col, cy, cx, 3)
    print(f"loaded {len(faces):,} triangles, atlas {side}px cell {cell} in {time.time()-t0:.1f}s", flush=True)

    if a.out.exists():
        shutil.rmtree(a.out)
    (a.out / "leaf").mkdir(parents=True)
    (a.out / "mid").mkdir()
    # update.npz (from dtp update): per-triangle status and the time the new walk saw it
    upd = None
    if (a.products / "update.npz").exists():
        u = np.load(a.products / "update.npz")
        upd = {"status": u["status"], "t": u["t_seen"].astype(np.float64)}
        tri_area = np.linalg.norm(np.cross(verts[faces[:, 1]] - verts[faces[:, 0]],
                                           verts[faces[:, 2]] - verts[faces[:, 0]]), axis=1) / 2
    tile_info = {}

    def info(uri, sel):
        """Status of a tile's surface and when the new walk saw it (for the live update)."""
        if upd is None:
            return
        st, t, ar = upd["status"][sel], upd["t"][sel], tri_area[sel]
        m2 = {nm: round(float(ar[st == k].sum()), 3) for k, nm in enumerate(("unseen", "confirmed", "changed", "improved"))}
        new = (st >= 2) & np.isfinite(t)
        conf = (st == 1) & np.isfinite(t)
        status = "changed" if m2["changed"] > 0.02 else "improved" if m2["improved"] > 0.02 else \
            "confirmed" if m2["confirmed"] > 0.3 * max(sum(m2.values()), 1e-9) else "unseen"
        tile_info[uri] = {"status": status, "m2": m2,
                          "t_switch": float(t[new].max()) if new.any() else (float(np.median(t[conf])) if conf.any() else None),
                          "t_confirm": float(np.median(t[conf])) if conf.any() else None}
    lo_all, hi_all = verts.min(0), verts.max(0)
    cent = verts[faces].mean(1)
    sizes = {"root": 0, "mid": 0, "leaf": 0}
    counts = {"root": 0, "mid": 0, "leaf": 0}

    # --- root
    all_cells = cells[rc[:, 0], rc[:, 1]]
    fill_unseen(all_cells, cell, cent)
    rv, rf = cluster(verts, faces, a.root_voxel)
    sizes["root"] += write_textured(a.out / "root.glb", *packed(
        rv[rf].reshape(-1, 3), bake(rv, rf, verts, faces, all_cells, cell, a.root_cell), a.root_cell, a.jpeg))
    counts["root"] = len(rf)
    print(f"root {len(rf):,} triangles  {sizes['root']/1e6:.1f} MB  {time.time()-t0:.0f}s", flush=True)

    # --- mid + leaf
    # grid fixed to the map origin, so tiles of two versions of the site line up one to one
    mid_ij = column_keys(cent, np.zeros(3), a.mid)
    leaf_ij = column_keys(cent, np.zeros(3), a.leaf)
    info("root.glb", np.arange(len(faces)))
    children = []
    for key in np.unique(mid_ij, axis=0):
        sel = np.flatnonzero((mid_ij == key).all(1))
        mv, mf, _ = sub_mesh(verts, faces[sel])
        mlo, mhi = mv.min(0), mv.max(0)
        sv, sf = cluster(mv, mf, a.mid_voxel)
        name = f"mid/{key[0]}_{key[1]}.glb"
        sizes["mid"] += write_textured(a.out / name, *packed(
            sv[sf].reshape(-1, 3), bake(sv, sf, mv, mf, all_cells[sel], cell, a.mid_cell), a.mid_cell, a.jpeg))
        info(name, sel)
        counts["mid"] += len(sf)
        leaves = []
        sub = leaf_ij[sel]
        for lkey in np.unique(sub, axis=0):
            ls = sel[(sub == lkey).all(1)]
            corners = verts[faces[ls]].reshape(-1, 3)
            llo, lhi = corners.min(0), corners.max(0)
            n = len(ls)
            lname = f"leaf/{lkey[0]}_{lkey[1]}.glb"
            sizes["leaf"] += write_textured(a.out / lname, *packed(corners, all_cells[ls], cell, a.jpeg))
            counts["leaf"] += n
            info(lname, ls)
            leaves.append({"boundingVolume": {"box": box(llo, lhi)}, "geometricError": 0.0,
                           "content": {"uri": lname}})
        # geometric error = the tile's real coarseness (triangle and texel size), so the browser
        # swaps in the full-resolution leaves before the coarse triangles show
        children.append({"boundingVolume": {"box": box(mlo, mhi)}, "geometricError": a.mid_voxel,
                         "refine": "REPLACE", "content": {"uri": name}, "children": leaves})
        print(f"mid {name}: {len(sel):,} -> {len(sf):,} tris, {len(leaves)} leaves  {time.time()-t0:.0f}s", flush=True)

    tileset = {
        "asset": {"version": "1.1", "generator": "dt build_tiles"},
        "geometricError": 2.0,
        "root": {"boundingVolume": {"box": box(lo_all, hi_all)}, "geometricError": a.root_voxel, "refine": "REPLACE",
                 "content": {"uri": "root.glb"}, "children": children},
    }
    (a.out / "tileset.json").write_text(json.dumps(tileset))
    prev = json.loads(a.level_from.read_text()) if a.level_from else None
    T_level = np.array(prev["T_level"]) if prev else level_transform(verts, faces)
    lv = verts @ T_level[:3, :3].T
    # floor height (levelled frame): the lowest big horizontal surface
    tri = lv[faces]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ar = np.linalg.norm(n, axis=1) / 2
    flat = np.abs(n[:, 2]) > 0.98 * 2 * np.maximum(ar, 1e-12)
    zc = tri.mean(1)[:, 2]
    hist, edges = np.histogram(zc[flat], bins=np.arange(lv[:, 2].min(), lv[:, 2].max() + 0.05, 0.05), weights=ar[flat])
    floor = float(edges[np.flatnonzero(hist > 0.25 * hist.max())[0]] + 0.025) if hist.size else float(lv[:, 2].min())
    if prev:
        floor = prev["floor_z"]
    import hashlib
    for uri in ["root.glb"] + [c["content"]["uri"] for c in children] + \
               [l["content"]["uri"] for c in children for l in c["children"]]:
        tile_info.setdefault(uri, {})["sha1"] = hashlib.sha1((a.out / uri).read_bytes()).hexdigest()[:16]
    meta = {"frame": "map (z up), same as the twin and SLAM trajectory", "bounds": [lo_all.tolist(), hi_all.tolist()],
            "floor_z": round(floor, 3), "T_level": T_level.round(8).tolist(),
            "triangles": counts, "bytes": sizes, "tiles": tile_info, "leaf_m": a.leaf, "mid_m": a.mid, "seconds": round(time.time() - t0, 1)}
    (a.out / "meta.json").write_text(json.dumps(meta, indent=2))
    print(json.dumps(meta, indent=2))


if __name__ == "__main__":
    main()
