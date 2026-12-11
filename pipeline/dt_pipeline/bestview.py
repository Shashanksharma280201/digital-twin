"""Best-view texturing (GPU): colour each mesh triangle from its best few views instead of a blend of all.

A weighted blend of every frame is safe but soft: small pose errors smear detail. Here
(after Waechter et al. 2014, "Let there be color!", simplified):

1. View quality per triangle and frame: sharpness x centrality x cos(view angle) / depth^2. A frame
   counts only when the triangle's centre and all three corners are in front in it (z-buffer).
   The best ``TOPK`` frames per triangle are kept.
2. Photo-consistency: a candidate whose colour for the triangle disagrees with the others' median is
   dropped. It is usually looking at something in front of the surface the mesh lacks.
3. Neighbour agreement: neighbouring triangles prefer the same frame (Potts term, iterated
   conditional modes), so there are fewer seams.
4. Each texel takes the per-channel median of the chosen frame and the next two best (bilinear
   samples). Detail all of them show stays sharp; edge bleed that only one shows is dropped.
5. Seam levelling: each triangle's corner colours are pulled to the mean of all triangles at that
   vertex, and the offset is spread over the triangle by barycentric weights.

Frames come gain-corrected (``viewalign.solve_gains``) and usually pose-refined (``align_keyframes``).
"""

from __future__ import annotations

import numpy as np
import torch
import torch.nn.functional as Fn

from . import gpu

TOPK = 6
SMOOTH = 0.5  # cost of disagreeing with one neighbour, in units of relative view quality
ICM_ITERS = 6
MEDIAN_VIEWS = 3


def face_edges(faces: np.ndarray) -> np.ndarray:
    """Pairs of triangles that share an edge, (E, 2)."""
    e = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    e.sort(1)
    fid = np.tile(np.arange(len(faces)), 3)
    key = e[:, 0].astype(np.int64) * (int(faces.max()) + 1) + e[:, 1]
    o = np.argsort(key, kind="stable")
    k, f = key[o], fid[o]
    same = k[1:] == k[:-1]
    return np.column_stack([f[:-1][same], f[1:][same]])


def bilinear(img: torch.Tensor, u: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    """(N, C) samples of a (1, C, H, W) image at pixel coordinates u, v."""
    h, w = img.shape[-2:]
    grid = torch.stack([(u + 0.5) / w * 2 - 1, (v + 0.5) / h * 2 - 1], -1)[None, None]
    return Fn.grid_sample(img, grid, mode="bilinear", padding_mode="border", align_corners=False)[0, :, 0].T


def _frame(f, gain, dev):
    """Gain-corrected (1, 3, H, W) BGR float image."""
    return (torch.as_tensor(f.bgr, device=dev).float() / gain.flip(0)).permute(2, 0, 1)[None]


def best_view_colours(verts: np.ndarray, faces: np.ndarray, normals: np.ndarray, texel_xyz: np.ndarray,
                      texel_bary: np.ndarray, kf, gains: torch.Tensor, K: np.ndarray, max_depth: float = 15.0,
                      dev: torch.device | None = None) -> tuple[np.ndarray, np.ndarray, dict]:
    """RGB uint8 per texel and a seen mask.

    Texels are grouped by triangle: texel ``t`` lies on triangle ``t // nb`` with barycentrics
    ``texel_bary[t % nb]`` (``nb = len(texel_bary)``), as ``texture.texel_positions`` lays them out.
    ``kf``: keyframes (``.bgr``, ``.T_wc``, ``.sharp``); ``gains``: (frames, 3) RGB.
    """
    dev = dev or gpu.device()
    nb, nF = len(texel_bary), len(faces)
    V = torch.as_tensor(verts, dtype=torch.float32, device=dev)
    Fc = torch.as_tensor(faces, dtype=torch.long, device=dev)
    C = V[Fc].mean(1)
    N = torch.as_tensor(normals, dtype=torch.float32, device=dev)
    best_s = torch.zeros((nF, TOPK), device=dev)
    best_l = torch.full((nF, TOPK), -1, dtype=torch.long, device=dev)
    best_c = torch.zeros((nF, TOPK, 3), device=dev)
    for j, f in enumerate(kf):
        h, w = f.bgr.shape[:2]
        u, v, z = gpu.project(C, f.T_wc, K)
        idx, ui, vi, d = gpu.visible(u, v, z, w, h, max_depth)
        uc, vc, zc = gpu.project(V, f.T_wc, K)
        vis_v = torch.zeros(len(V), dtype=torch.bool, device=dev)
        vis_v[gpu.visible(uc, vc, zc, w, h, max_depth)[0]] = True
        cor = Fc[idx]
        ok = ((uc[cor] >= 0) & (uc[cor] < w - 1) & (vc[cor] >= 0) & (vc[cor] < h - 1) & (zc[cor] > 0.1)
              & vis_v[cor]).all(1)
        idx, ui, vi, d = idx[ok], ui[ok], vi[ok], d[ok]
        if len(idx) == 0:
            continue
        ray = torch.as_tensor(f.T_wc[:3, 3], dtype=torch.float32, device=dev) - C[idx]
        cos = (N[idx] * ray).sum(1).abs() / ray.norm(dim=1).clamp_min(1e-6)
        r2 = ((ui - w / 2) / (w / 2)) ** 2 + ((vi - h / 2) / (h / 2)) ** 2
        s = f.sharp * (1.0 - 0.4 * r2).clamp(0.2, 1.0) * cos / d.clamp_min(0.5) ** 2
        s = torch.where(cos > 0.2, s, torch.zeros_like(s))  # grazing views smear texture
        img = _frame(f, gains[j], dev)
        col = bilinear(Fn.avg_pool2d(img, 5, 1, 2), u[idx], v[idx]).flip(-1)
        cs = torch.cat([best_s[idx], s[:, None]], 1)
        cl = torch.cat([best_l[idx], torch.full((len(idx), 1), j, dtype=torch.long, device=dev)], 1)
        cc = torch.cat([best_c[idx], col[:, None]], 1)
        top = cs.topk(TOPK, 1)
        best_s[idx] = top.values
        best_l[idx] = cl.gather(1, top.indices)
        best_c[idx] = cc.gather(1, top.indices[:, :, None].expand(-1, -1, 3))
    stats = {}

    # 2. photo-consistency
    valid = best_s > 0
    med = torch.nanmedian(torch.where(valid[:, :, None], best_c, torch.full_like(best_c, float("nan"))), 1).values
    dev_c = (best_c - med[:, None]).abs().mean(2)
    outlier = valid & (valid.sum(1, keepdim=True) >= 3) & (dev_c > 20.0 + 0.15 * med.mean(1, keepdim=True))
    outlier[torch.arange(nF, device=dev), dev_c.masked_fill(~valid, float("inf")).argmin(1)] = False
    stats["candidates_rejected_pct"] = round(100 * float(outlier.sum() / valid.sum().clamp_min(1)), 1)
    best_s = torch.where(valid & ~outlier, best_s, torch.zeros_like(best_s))
    order = best_s.argsort(1, descending=True)
    best_s, best_l = best_s.gather(1, order), best_l.gather(1, order)
    valid = best_s > 0

    # 3. neighbour agreement
    D = torch.where(valid, 1 - best_s / best_s[:, :1].clamp_min(1e-12), torch.full_like(best_s, 1e9))
    E = torch.as_tensor(face_edges(faces), dtype=torch.long, device=dev)
    choice = torch.zeros(nF, dtype=torch.long, device=dev)
    for _ in range(ICM_ITERS):
        lab = best_l.gather(1, choice[:, None])[:, 0]
        cost = D.clone()
        for k in range(TOPK):
            dis = torch.zeros(nF, device=dev)
            dis.index_add_(0, E[:, 0], (best_l[E[:, 0], k] != lab[E[:, 1]]).float())
            dis.index_add_(0, E[:, 1], (best_l[E[:, 1], k] != lab[E[:, 0]]).float())
            cost[:, k] += SMOOTH * dis
        choice = cost.argmin(1)
    lab = best_l.gather(1, choice[:, None])[:, 0]
    seen_f = valid[:, 0]
    lab[~seen_f] = -1
    stats["faces_switched_by_smoothing_pct"] = round(100 * float((choice != 0).float().mean()), 1)

    # 4. median of the chosen view and the next best two
    rest = torch.where(valid & (torch.arange(TOPK, device=dev)[None] != choice[:, None]), best_s,
                       torch.zeros_like(best_s)).topk(MEDIAN_VIEWS - 1, 1)
    labs = [lab] + [torch.where(rest.values[:, r] > 0, best_l.gather(1, rest.indices[:, r:r + 1])[:, 0],
                                torch.full_like(lab, -1)) for r in range(MEDIAN_VIEWS - 1)]
    T = len(texel_xyz)
    X = torch.as_tensor(texel_xyz, dtype=torch.float32, device=dev)
    tex_face = torch.arange(T, device=dev) // nb
    rgb_r = torch.full((MEDIAN_VIEWS, T, 3), float("nan"), device=dev)
    corner_r = torch.full((MEDIAN_VIEWS, nF, 3, 3), float("nan"), device=dev)
    groups = []  # per rank: faces and texels sorted by frame, with each frame's slice bounds
    for L in labs:
        fo = torch.argsort(L)
        to = torch.argsort(L[tex_face])
        fb = torch.searchsorted(L[fo], torch.arange(len(kf) + 1, device=dev))
        tb = torch.searchsorted(L[tex_face][to], torch.arange(len(kf) + 1, device=dev))
        groups.append((fo, fb.tolist(), to, tb.tolist()))
    for j, f in enumerate(kf):
        img = blur = None
        for r, (fo, fb, to, tb) in enumerate(groups):
            fj = fo[fb[j]:fb[j + 1]]
            if len(fj) == 0:
                continue
            if img is None:
                img = _frame(f, gains[j], dev)
                blur = Fn.avg_pool2d(img, 5, 1, 2)
            ti = to[tb[j]:tb[j + 1]]
            u, v, _ = gpu.project(X[ti], f.T_wc, K)
            rgb_r[r, ti] = bilinear(img, u, v).flip(-1)
            u, v, _ = gpu.project(V[Fc[fj].reshape(-1)], f.T_wc, K)
            corner_r[r, fj] = bilinear(blur, u, v).flip(-1).reshape(-1, 3, 3)
    rgb = torch.nan_to_num(torch.nanmedian(rgb_r, 0).values, 128.0)
    corner = torch.nan_to_num(torch.nanmedian(corner_r, 0).values, 128.0)
    del rgb_r, corner_r

    # 5. seam levelling
    fs = torch.nonzero(seen_f).squeeze(1)
    vsum = torch.zeros((len(verts), 3), device=dev).index_add_(0, Fc[fs].reshape(-1), corner[fs].reshape(-1, 3))
    vcnt = torch.zeros(len(verts), device=dev).index_add_(0, Fc[fs].reshape(-1), torch.ones(len(fs) * 3, device=dev))
    off = (vsum / vcnt.clamp_min(1)[:, None])[Fc] - corner  # (faces, corners, rgb)
    B = torch.as_tensor(texel_bary, dtype=torch.float32, device=dev)
    rgb += (off[tex_face] * B[torch.arange(T, device=dev) % nb][:, :, None]).sum(1)

    seen = seen_f[tex_face]
    out = torch.full((T, 3), 128.0, device=dev)
    out[seen] = rgb[seen]
    stats["views_used"] = int(torch.unique(lab[seen_f]).numel())
    return out.clamp(0, 255).to(torch.uint8).cpu().numpy(), seen.cpu().numpy(), stats
