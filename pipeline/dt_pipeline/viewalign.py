"""Per-frame camera alignment and joint exposure / white balance for colouring (GPU, PyTorch).

Why: each camera pose comes from the LiDAR trajectory, the extrinsic and the camera clock offset.
Small errors in any of them (measured ~0.8 deg median per frame on real captures) put the same
surface at slightly different pixels in each frame, so blended colour is soft and edges appear twice.

* ``align_keyframes``: rigid photometric alignment in the spirit of Zhou & Koltun 2014. A colour model
  of sample points is built from all keyframes; each frame then gets a small 6-DoF pose correction
  (coarse-to-fine, L-BFGS, Huber loss, brightness gain/offset per frame) that brings the image onto
  the model. Two rounds. Corrections larger than ``rot_lim_deg`` / ``trans_lim_m`` or that do not
  lower the cost are rejected and the frame keeps its pose.
* ``align_with_cache``: the corrections are saved per keyframe time (products/camera_align.npz), so
  ``dtp texture`` and ``dtp colorize`` align once between them. Frames between aligned keyframes
  get the time-interpolated correction of their neighbours; without a saved alignment only a
  sparser set (every ``min_move`` m / ``min_turn`` deg) is aligned and the rest interpolated.
* ``solve_gains``: one gain per frame and colour channel, solved for all frames together
  (observed = gain[frame] * colour[point], robust alternating means in log space). Unlike the
  frame-by-frame estimate it cannot drift, and it also removes white-balance changes.
"""

from __future__ import annotations

import hashlib
import logging
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as Fn
from scipy.spatial.transform import Rotation, Slerp

from . import gpu
from .colmap import sharpness

log = logging.getLogger("dtp")

LUM_RGB = (0.299, 0.587, 0.114)
LUM_BGR = LUM_RGB[::-1]


@dataclass
class Keyframe:
    src: object  # uint8 HxWx3 BGR, or a callable that decodes it again on every call (see ``bgr``)
    T_wc: np.ndarray  # world <- camera (OpenCV optical)
    sharp: float  # sharpness relative to the running median (0.3 .. 2)
    stamp: float = float("nan")  # camera time on the trajectory clock (offset applied)
    cam: int = 0  # which rig camera (index into Rig.cameras)
    K: np.ndarray | None = None  # this camera's intrinsics; None = the K passed to the functions
    hw: tuple | None = None  # image (height, width); filled in from ``src`` when it is an array

    def __post_init__(self):
        if self.hw is None and isinstance(self.src, np.ndarray):
            self.hw = self.src.shape[:2]

    @property
    def bgr(self) -> np.ndarray:
        """The image. A keyframe read from a bag keeps only the compressed message and decodes it
        here, so thousands of keyframes fit in memory (a decoded 1280x720 frame is 2.8 MB)."""
        return self.src() if callable(self.src) else self.src


def intrinsics(f: Keyframe, K: np.ndarray) -> np.ndarray:
    return f.K if f.K is not None else K


def select_keyframes(frames, tr, T_lidar_optical, time_offset=0.0, min_move=0.05, min_turn=4.0,
                     blur_skip=0.6, holdout=0, stats=None, cam=0, K=None):
    """Keyframes by camera motion, blurred frames skipped. ``frames`` yields ``(stamp, bgr or callable)``.
    ``cam``, ``K``: the camera's index and intrinsics, stored on each keyframe."""
    stats = stats if stats is not None else {}
    for k in ("frames", "used", "blurred", "still"):
        stats.setdefault(k, 0)
    last, recent = None, deque(maxlen=31)
    for i, (stamp, bgr) in enumerate(frames):
        stats["frames"] += 1
        if holdout and i % holdout == 0:
            continue
        t = stamp + time_offset
        if not tr.covers(np.array([t]))[0]:
            continue
        T_wc = tr.interpolate(t)[0] @ T_lidar_optical
        if last is not None:
            moved = np.linalg.norm(T_wc[:3, 3] - last[:3, 3])
            turned = np.degrees(Rotation.from_matrix(last[:3, :3].T @ T_wc[:3, :3]).magnitude())
            if moved < min_move and turned < min_turn:
                stats["still"] += 1
                continue
        img = bgr() if callable(bgr) else bgr
        sh = sharpness(img)
        recent.append(sh)
        med = float(np.median(recent))
        if len(recent) > 5 and sh < blur_skip * med:
            stats["blurred"] += 1
            continue
        last = T_wc
        stats["used"] += 1
        # A loader that can be called again later (``reusable``) is kept instead of the pixels.
        src = bgr if callable(bgr) and getattr(bgr, "reusable", False) else img
        yield Keyframe(src, T_wc, float(np.clip(sh / max(med, 1e-6), 0.3, 2.0)), t, cam, K, img.shape[:2])


def grey(bgr: np.ndarray, dev) -> torch.Tensor:
    return torch.as_tensor(bgr, device=dev).float() @ torch.tensor(LUM_BGR, device=dev)


def so3_exp(w: torch.Tensor) -> torch.Tensor:
    th = w.norm() + 1e-12
    k = w / th
    Kx = torch.zeros(3, 3, dtype=w.dtype, device=w.device)
    Kx[0, 1], Kx[0, 2], Kx[1, 0], Kx[1, 2], Kx[2, 0], Kx[2, 1] = -k[2], k[1], k[2], -k[0], -k[1], k[0]
    return torch.eye(3, dtype=w.dtype, device=w.device) + torch.sin(th) * Kx + (1 - torch.cos(th)) * (Kx @ Kx)


def refine_frame(pts: torch.Tensor, val: torch.Tensor, g_img: torch.Tensor, T_wc: np.ndarray, K: np.ndarray,
                 rot_lim_deg: float = 3.0, trans_lim_m: float = 0.05, levels=(4, 2, 1), iters: int = 15,
                 prior: float = 1e-3):
    """Pose correction of one frame against model points ``pts`` (N,3) with grey values ``val`` (N,).

    ``g_img``: the frame's grey image (H,W) on the same device. Returns ``(T_wc, report)``, with the
    input pose and ``report=None`` when the correction is rejected.
    """
    dev = pts.device
    T_cw = torch.as_tensor(np.linalg.inv(T_wc), dtype=torch.float32, device=dev)
    pc0 = pts @ T_cw[:3, :3].T + T_cw[:3, 3]
    x = torch.zeros(6, device=dev, requires_grad=True)
    ab = torch.tensor([1.0, 0.0], device=dev, requires_grad=True)  # brightness gain, offset
    scale = torch.full((6,), 0.01, device=dev)  # one unit = 0.57 deg or 1 cm

    def sample(img_l, f, x):
        pc = pc0 @ so3_exp(x[:3] * scale[:3]).T + x[3:] * scale[3:]
        z = pc[:, 2].clamp_min(0.05)
        u = (pc[:, 0] / z * float(K[0, 0]) + float(K[0, 2])) / f
        v = (pc[:, 1] / z * float(K[1, 1]) + float(K[1, 2])) / f
        h, w = img_l.shape[-2:]
        grid = torch.stack([(u + 0.5) / w * 2 - 1, (v + 0.5) / h * 2 - 1], -1)[None, None]
        s = Fn.grid_sample(img_l, grid, mode="bilinear", padding_mode="zeros", align_corners=False)[0, 0, 0]
        return s, (u > 1) & (u < w - 2) & (v > 1) & (v < h - 2)

    def cost(img_l, f, x, ab):
        s, inside = sample(img_l, f, x)
        r = (ab[0] * s + ab[1] - val)[inside]
        if len(r) == 0:  # the trial pose sees none of the model; a large finite cost keeps line search sane
            return (x ** 2).sum() * 0 + 1e6
        return Fn.huber_loss(r, torch.zeros_like(r), delta=12.0) + prior * (x ** 2).sum()

    full = g_img[None, None]
    with torch.no_grad():
        s0, ins0 = sample(full, 1, torch.zeros(6, device=dev))
        if int(ins0.sum()) < 500:
            return T_wc, None
        A = torch.stack([s0[ins0], torch.ones_like(s0[ins0])], 1)
        ab.data = torch.linalg.lstsq(A, val[ins0][:, None]).solution[:, 0]
        c_before = float(cost(full, 1, torch.zeros(6, device=dev), ab))
    for f in levels:
        img_l = Fn.avg_pool2d(Fn.avg_pool2d(full, f), 3, 1, 1) if f > 1 else full  # coarse = wider basin
        opt = torch.optim.LBFGS([x, ab], lr=1, max_iter=iters, line_search_fn="strong_wolfe")

        def closure():
            opt.zero_grad()
            c = cost(img_l, f, x, ab)
            c.backward()
            return c
        try:
            opt.step(closure)
        except (IndexError, RuntimeError):  # line search failure: keep the frame's pose
            return T_wc, None
        if not torch.isfinite(x).all():
            return T_wc, None
    with torch.no_grad():
        c_after = float(cost(full, 1, x, ab))
        xs = (x * scale).detach()
        rot_deg = float(torch.rad2deg(xs[:3].norm()))
        trans = float(xs[3:].norm())
    if not (c_after < 0.98 * c_before and rot_deg < rot_lim_deg and trans < trans_lim_m):
        return T_wc, None
    d = np.eye(4)
    d[:3, :3] = so3_exp(xs[:3]).double().cpu().numpy()
    d[:3, 3] = xs[3:].double().cpu().numpy()
    return np.linalg.inv(d @ np.linalg.inv(T_wc)), {"rot_deg": rot_deg, "trans_m": trans,
                                                    "cost_before": c_before, "cost_after": c_after}


def _model(pts: torch.Tensor, kf: list[Keyframe], K: np.ndarray, max_depth: float, sharpen: float):
    from .colour import GpuColourer

    col = GpuColourer(pts, K, max_depth, sharpen=sharpen, dev=pts.device)
    for f in kf:
        col.add(f.bgr, f.T_wc, f.sharp, K=intrinsics(f, K))
    rgb = col.acc / col.weight.clamp_min(1e-9)[:, None]
    return rgb @ torch.tensor(LUM_RGB, device=pts.device), col.weight > 0


def align_keyframes(xyz: torch.Tensor, kf: list[Keyframe], K: np.ndarray, max_depth: float = 15.0,
                    sharpen: float = 3.0, rounds: int = 2, n_samples: int = 600_000) -> tuple[list[Keyframe], dict]:
    """Refine every keyframe's pose against a colour model of (a sample of) the surface points ``xyz``.

    The model is made from the frames themselves, so moving every frame the same way costs nothing
    photometrically and the set would drift a little each round. After each round the median
    correction (rotation in world axes about each camera centre, and camera-centre shift) is taken
    back out: on average the frames stay where the LiDAR trajectory put them, and only their
    differences are corrected.
    """
    dev = xyz.device
    pts = xyz[torch.randperm(len(xyz), device=dev)[:n_samples]] if len(xyz) > n_samples else xyz
    kf = list(kf)
    report = {}
    for rnd in range(rounds):
        val, seen = _model(pts, kf, K, max_depth, sharpen)
        old = [f.T_wc for f in kf]
        rots = []
        for j, f in enumerate(kf):
            h, w = f.hw
            Kf = intrinsics(f, K)
            u, v, z = gpu.project(pts, f.T_wc, Kf)
            vis = gpu.visible(u, v, z, w, h, max_depth, cell=8)[0]
            vis = vis[seen[vis]]
            T_new, rep = refine_frame(pts[vis], val[vis], grey(f.bgr, dev), f.T_wc, Kf)
            if rep is not None:
                rots.append(rep["rot_deg"])
                kf[j] = replace(f, T_wc=T_new)
        r = np.array([Rotation.from_matrix(f.T_wc[:3, :3] @ T[:3, :3].T).as_rotvec() for f, T in zip(kf, old)])
        t = np.array([f.T_wc[:3, 3] - T[:3, 3] for f, T in zip(kf, old)])
        r_med, t_med = np.median(r, 0), np.median(t, 0)
        undo = Rotation.from_rotvec(-r_med).as_matrix()
        for j, f in enumerate(kf):
            T = f.T_wc.copy()
            T[:3, :3] = undo @ T[:3, :3]
            T[:3, 3] -= t_med
            kf[j] = replace(f, T_wc=T)
        report[f"round{rnd}"] = {"moved": len(rots), "of": len(kf),
                                 "rot_deg_median": round(float(np.median(rots)), 2) if rots else 0.0,
                                 "rot_deg_p90": round(float(np.percentile(rots, 90)), 2) if rots else 0.0,
                                 "common_removed_deg": round(float(np.degrees(np.linalg.norm(r_med))), 3),
                                 "common_removed_mm": round(float(1000 * np.linalg.norm(t_med)), 1)}
    log.info("align: %s", report)
    return kf, report


def thin(kf: list[Keyframe], min_move: float, min_turn: float) -> list[int]:
    """Indices of a sparser keyframe set: each moved >= ``min_move`` m or turned >= ``min_turn`` deg."""
    keep, last = [], None
    for i, f in enumerate(kf):
        if last is not None:
            moved = np.linalg.norm(f.T_wc[:3, 3] - last[:3, 3])
            turned = np.degrees(Rotation.from_matrix(last[:3, :3].T @ f.T_wc[:3, :3]).magnitude())
            if moved < min_move and turned < min_turn:
                continue
        keep.append(i)
        last = f.T_wc
    return keep


def corrections(before: list[Keyframe], after: list[Keyframe]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Keyframe times, cameras and camera-frame corrections ``D`` (n,4,4): ``T_after = T_before @ D``."""
    stamps = np.array([f.stamp for f in before])
    cams = np.array([f.cam for f in before])
    D = np.stack([np.linalg.inv(b.T_wc) @ a.T_wc for b, a in zip(before, after)])
    return stamps, cams, D


def apply_corrections(kf: list[Keyframe], stamps: np.ndarray, D: np.ndarray,
                      cams: np.ndarray | None = None) -> list[Keyframe]:
    """Each keyframe gets its camera's correction interpolated at its time (Slerp; nearest beyond the
    ends). A camera with no saved corrections keeps its poses."""
    cams = np.zeros(len(stamps), int) if cams is None else np.asarray(cams)
    out = list(kf)
    for c in sorted({f.cam for f in kf}):
        idx = [i for i, f in enumerate(kf) if f.cam == c]
        sel = cams == c
        if not sel.any():
            continue
        for i, g in zip(idx, _apply_one([kf[i] for i in idx], stamps[sel], D[sel])):
            out[i] = g
    return out


def _apply_one(kf: list[Keyframe], stamps: np.ndarray, D: np.ndarray) -> list[Keyframe]:
    order = np.argsort(stamps, kind="stable")
    stamps, D = stamps[order], D[order]
    uniq = np.concatenate([[True], np.diff(stamps) > 0])
    stamps, D = stamps[uniq], D[uniq]
    t = np.clip([f.stamp for f in kf], stamps[0], stamps[-1])
    if len(stamps) == 1:
        R = np.repeat(D[:1, :3, :3], len(kf), 0)
        tr = np.repeat(D[:1, :3, 3], len(kf), 0)
    else:
        R = Slerp(stamps, Rotation.from_matrix(D[:, :3, :3]))(t).as_matrix()
        tr = np.stack([np.interp(t, stamps, D[:, k, 3]) for k in range(3)], 1)
    out = []
    for f, r, x in zip(kf, R, tr):
        d = np.eye(4)
        d[:3, :3], d[:3, 3] = r, x
        out.append(replace(f, T_wc=f.T_wc @ d))
    return out


def alignment_key(traj_path: Path, T_lidar_optical: np.ndarray, time_offset) -> str:
    """What a saved alignment depends on: the trajectory file, the camera mount(s) and the clock
    offset(s) (arrays of any shape, e.g. one per camera)."""
    h = hashlib.sha1(Path(traj_path).read_bytes())
    h.update(np.round(np.asarray(T_lidar_optical, float), 9).tobytes())
    h.update(np.round(np.asarray(time_offset, float), 9).tobytes())
    return h.hexdigest()


def align_with_cache(xyz: torch.Tensor, kf: list[Keyframe], K: np.ndarray, max_depth: float = 15.0,
                     cache: Path | None = None, key: str = "", min_move: float = 0.1,
                     min_turn: float = 8.0) -> tuple[list[Keyframe], dict]:
    """Aligned keyframes, reusing ``cache`` when it was saved for the same ``key`` from images at
    least as wide as these (a texture run at full size is reused by colorize at half size, not back).

    Otherwise aligns a sparser subset (``thin``), interpolates its corrections onto all keyframes and,
    with ``cache`` given, saves them there.
    """
    if not kf:
        return kf, {}
    if not np.isfinite([f.stamp for f in kf]).all():  # no times: nothing to interpolate by
        return align_keyframes(xyz, kf, K, max_depth)
    ncam = len({f.cam for f in kf})
    if cache is not None and Path(cache).exists():
        with np.load(cache) as z:
            cams = z["cams"] if "cams" in z else np.zeros(len(z["stamps"]), int)
            if (str(z["key"]) == key and int(z["width"]) >= kf[0].hw[1]
                    and {f.cam for f in kf} <= set(cams.tolist())):
                log.info("align: reusing %s", cache)
                return (apply_corrections(kf, z["stamps"], z["D"], cams),
                        {"reused": str(cache), "keyframes": len(z["stamps"])})
    idx = [i for c in sorted({f.cam for f in kf})
           for i in (lambda sel: [sel[j] for j in thin([kf[k] for k in sel], min_move, min_turn)])(
               [k for k, f in enumerate(kf) if f.cam == c])]
    sub = [kf[i] for i in idx]
    done, report = align_keyframes(xyz, sub, K, max_depth)
    stamps, cams, D = corrections(sub, done)
    if cache is not None:
        np.savez(cache, stamps=stamps, cams=cams, D=D, key=np.array(key), width=np.array(kf[0].hw[1]))
        report["saved"] = str(cache)
    report["aligned_keyframes"] = len(sub)
    if ncam > 1:
        report["cameras"] = ncam
    if len(sub) == len(kf):
        out = list(kf)
        for i, f in zip(idx, done):
            out[i] = f
        return out, report
    return apply_corrections(kf, stamps, D, cams), report


def solve_gains(xyz: torch.Tensor, kf: list[Keyframe], K: np.ndarray, max_depth: float = 15.0,
                n_points: int = 300_000, iters: int = 8) -> torch.Tensor:
    """(frames, 3) RGB gains with observed = gain[frame] * colour[point]; the median frame keeps gain 1."""
    dev = xyz.device
    n = min(n_points, len(xyz))
    pts = xyz[torch.randperm(len(xyz), device=dev)[:n]]
    F, P, O = [], [], []
    for j, f in enumerate(kf):
        h, w = f.hw
        u, v, z = gpu.project(pts, f.T_wc, intrinsics(f, K))
        idx, ui, vi, _ = gpu.visible(u, v, z, w, h, max_depth, cell=16)
        obs = torch.as_tensor(f.bgr, device=dev)[vi, ui].flip(-1).float()
        ok = (obs.min(1).values > 8) & (obs.max(1).values < 243)  # not black, not clipped
        F.append(torch.full((int(ok.sum()),), j, device=dev))
        P.append(idx[ok])
        O.append(obs[ok].log())
    if not kf or sum(len(p) for p in P) == 0:
        return torch.ones((len(kf), 3), device=dev)
    F, P, O = torch.cat(F), torch.cat(P), torch.cat(O)
    nf = len(kf)
    lg = torch.zeros((nf, 3), device=dev)
    cnt = torch.zeros(n, device=dev).index_add_(0, P, torch.ones(len(P), device=dev))
    multi = cnt[P] >= 2  # a point seen once says nothing about gains
    fc = torch.zeros(nf, device=dev).index_add_(0, F[multi], torch.ones(int(multi.sum()), device=dev))
    for _ in range(iters):
        lc = torch.zeros((n, 3), device=dev).index_add_(0, P, O - lg[F]) / cnt.clamp_min(1)[:, None]
        res = (O - lc[P])[multi].clamp(-0.7, 0.7)
        lg = torch.zeros((nf, 3), device=dev).index_add_(0, F[multi], res) / fc.clamp_min(1)[:, None]
        lg = lg - lg.mean(1).median()
    return lg.exp().clamp(0.33, 3.0)


def gain_stats(g: torch.Tensor) -> dict:
    gm = g.mean(1).cpu().numpy()
    wb = (g / g.mean(1, keepdim=True)).cpu().numpy()
    return {"exposure_gain_p5_p95": [round(float(np.percentile(gm, q)), 2) for q in (5, 95)],
            "white_balance_p5_p95_rgb": [[round(float(np.percentile(wb[:, c], q)), 3) for q in (5, 95)]
                                         for c in range(3)]}
