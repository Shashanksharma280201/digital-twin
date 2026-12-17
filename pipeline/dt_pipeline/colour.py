"""GPU colouring of map points and mesh vertices from the camera, with exposure compensation.

* Keyframes only: a frame is used when the camera moved >= ``min_move`` m or turned >= ``min_turn``
  degrees since the last used frame (thousands of near-identical frames add time, not colour).
* Blurred frames (sharpness below ``blur_skip`` x running median) are skipped.
* Exposure: the ZED's auto-exposure changes as the rig turns between bright and dark views, and
  averaging those frames washes colours out. Each frame's gain is estimated against the colours
  already accumulated for the points it sees (median brightness ratio) and divided out.
* Best views win: weight = (sharpness x centrality / depth^2) ** sharpen.
* Any number of cameras: ``colour_keyframes`` takes keyframes from all of them.
* Optional (``colour_frames(align=True, joint_gains=True)``, the default in ``dtp colorize``): each
  keyframe's pose is refined photometrically and exposure / white balance are solved over all
  keyframes together first (``viewalign``).
"""

from __future__ import annotations

import logging

import numpy as np
import torch

from . import gpu
from .geometry import Trajectory

log = logging.getLogger("dtp")

_LUM = (0.299, 0.587, 0.114)  # on RGB


class GpuColourer:
    def __init__(self, xyz: np.ndarray, K: np.ndarray, max_depth: float = 15.0, sharpen: float = 3.0,
                 exposure: bool = True, dev: torch.device | None = None, occluder=None):
        """``occluder``: ``gpu.MeshDepth``; points hidden behind the mesh in a frame take no colour from it."""
        self.dev = dev or gpu.device()
        self.occluder = occluder
        self.xyz = torch.as_tensor(xyz, dtype=torch.float32, device=self.dev)
        self.K, self.max_depth, self.sharpen, self.exposure = K, max_depth, sharpen, exposure
        self.acc = torch.zeros((len(xyz), 3), dtype=torch.float32, device=self.dev)
        self.weight = torch.zeros(len(xyz), dtype=torch.float32, device=self.dev)
        self.lum = torch.tensor(_LUM, device=self.dev)
        self.gains: list[float] = []

    def add(self, bgr: np.ndarray, T_world_cam: np.ndarray, sharp: float = 1.0, K: np.ndarray | None = None) -> int:
        """Add one frame; ``K``: its intrinsics when they differ from the colourer's."""
        h, w = bgr.shape[:2]
        img = torch.as_tensor(bgr, device=self.dev)
        Kf = self.K if K is None else K
        u, v, z = gpu.project(self.xyz, T_world_cam, Kf)
        occ = self.occluder
        dz = occ(T_world_cam, Kf, w, h, self.dev) if occ is not None else None
        idx, ui, vi, d = gpu.visible(u, v, z, w, h, self.max_depth, depth=dz, step=occ.step if occ else 4)
        if len(idx) == 0:
            return 0
        rgb = img[vi, ui].flip(-1).float()
        g = 1.0
        if self.exposure:
            seen = self.weight[idx] > 0
            if int(seen.sum()) > 500:
                ref = (self.acc[idx[seen]] / self.weight[idx[seen], None]) @ self.lum
                obs = rgb[seen] @ self.lum
                ok = (obs > 12) & (obs < 243) & (ref > 12)
                if int(ok.sum()) > 300:
                    g = float(torch.median(obs[ok] / ref[ok]).clamp(0.33, 3.0))
            rgb = rgb / g
        self.gains.append(g)
        r2 = ((ui - w / 2) / (w / 2)) ** 2 + ((vi - h / 2) / (h / 2)) ** 2
        centre = (1.0 - 0.4 * r2).clamp(0.2, 1.0)
        wgt = (sharp * centre / d.clamp_min(0.5) ** 2) ** self.sharpen
        self.acc.index_add_(0, idx, rgb * wgt[:, None])
        self.weight.index_add_(0, idx, wgt)
        return len(idx)

    def result(self, unseen=(128, 128, 128)) -> tuple[np.ndarray, np.ndarray]:
        seen = self.weight > 0
        rgb = torch.tensor(unseen, dtype=torch.float32, device=self.dev).repeat(len(self.xyz), 1)
        rgb[seen] = self.acc[seen] / self.weight[seen, None]
        return rgb.clamp(0, 255).to(torch.uint8).cpu().numpy(), seen.cpu().numpy()


def colour_frames(colourer: GpuColourer, frames, tr: Trajectory, T_lidar_optical: np.ndarray,
                  time_offset: float = 0.0, min_move: float = 0.05, min_turn: float = 4.0,
                  blur_skip: float = 0.6, holdout: int = 0, align: bool = False, joint_gains: bool = False,
                  align_cache=None, align_key: str = "") -> dict:
    """Feed ``(stamp, bgr)`` frames of one camera through keyframe selection, then ``colour_keyframes``.

    ``bgr`` may be a zero-argument callable, so frames that are skipped are never copied out.
    ``holdout``: frames whose stream index divides by this are never used, to score against them.
    """
    from .viewalign import select_keyframes

    stats: dict = {}
    keyframes = select_keyframes(frames, tr, T_lidar_optical, time_offset, min_move, min_turn, blur_skip,
                                 holdout, stats)
    return colour_keyframes(colourer, keyframes, align, joint_gains, align_cache, align_key, stats)


def colour_keyframes(colourer: GpuColourer, keyframes, align: bool = False, joint_gains: bool = False,
                     align_cache=None, align_key: str = "", stats: dict | None = None) -> dict:
    """Colour from keyframes (``viewalign.Keyframe``, any number of cameras; each may carry its own K).

    ``align``: refine every keyframe's pose photometrically first (``viewalign.align_keyframes``).
    ``joint_gains``: per-frame, per-channel gains solved over all keyframes together instead of the
    frame-by-frame exposure estimate. Either option keeps the keyframes in memory.
    ``align_cache`` / ``align_key``: reuse or save the alignment (``viewalign.align_with_cache``).
    """
    from .viewalign import align_with_cache, gain_stats, solve_gains

    stats = {} if stats is None else stats
    if not (align or joint_gains):
        for f in keyframes:
            colourer.add(f.bgr, f.T_wc, f.sharp, K=f.K)
        g = np.asarray(colourer.gains) if colourer.gains else np.ones(1)
        stats["exposure_gain_p5_p95"] = [round(float(np.percentile(g, 5)), 2), round(float(np.percentile(g, 95)), 2)]
        return stats
    kf = list(keyframes)
    if align:
        kf, stats["align"] = align_with_cache(colourer.xyz, kf, colourer.K, colourer.max_depth, align_cache, align_key)
    if not joint_gains:
        for f in kf:
            colourer.add(f.bgr, f.T_wc, f.sharp, K=f.K)
        return stats
    gains = solve_gains(colourer.xyz, kf, colourer.K, colourer.max_depth)
    colourer.exposure = False
    for f, g in zip(kf, gains):
        img = (torch.as_tensor(f.bgr, device=colourer.dev).float() / g.flip(0)).clamp(0, 255)  # gains are RGB
        colourer.add(img, f.T_wc, f.sharp, K=f.K)
    stats |= gain_stats(gains)
    return stats
