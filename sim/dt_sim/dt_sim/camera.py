"""Rendered camera images (camera/frames.csv + camera/<name>/%06d.png) -> JPEG + CameraInfo.

``name`` is ``left`` for the single ZED camera, or a rig ``cameras`` name (front, left45, ...).
"""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import cv2
import numpy as np

FRAME_ID = "zed_left_camera_optical_frame"


def camera_names(camera_dir: Path) -> list[str]:
    """Rendered camera folders: ``left`` alone (single ZED), or every rig camera."""
    d = Path(camera_dir)
    names = sorted(p.name for p in d.iterdir() if p.is_dir()) if d.exists() else []
    return ["left"] if "left" in names else names


def load_frames(camera_dir: Path, name: str = "left") -> list[tuple[int, float, Path]]:
    """[(index, t, png_path)] for frames whose ``name`` image exists; empty if no camera data."""
    csv = Path(camera_dir) / "frames.csv"
    if not csv.exists():
        return []
    data = np.loadtxt(csv, delimiter=",", skiprows=1, ndmin=2)
    frames = []
    for idx, t in data:
        png = Path(camera_dir) / name / f"{int(idx):06d}.png"
        if png.exists():
            frames.append((int(idx), float(t), png))
    return frames


def iter_jpeg(frames, quality: int = 90) -> Iterator[tuple[float, bytes, tuple[int, int]]]:
    for _, t, png in frames:
        img = cv2.imread(str(png), cv2.IMREAD_COLOR)
        if img is None:
            continue
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok:
            yield t, buf.tobytes(), (img.shape[1], img.shape[0])
