"""Per-frame alignment, joint gains and best-view texturing on a synthetic patterned wall."""
from dataclasses import replace

import numpy as np
import torch
from scipy.spatial.transform import Rotation

from dt_pipeline import bestview, texture, viewalign
from dt_pipeline.geometry import make_T
from dt_pipeline.viewalign import Keyframe, align_keyframes, refine_frame, grey, solve_gains

K = np.array([[300.0, 0, 160.0], [0, 300.0, 120.0], [0, 0, 1]])
W, H = 320, 240
WALL_Z = 2.0
DEV = torch.device("cpu")


def pattern(x, y):
    """RGB (N,3) in 0..255 of the wall at world (x, y): smooth blobs a few tens of pixels wide."""
    r = 128 + 50 * np.sin(2 * np.pi * x / 0.35) + 40 * np.cos(2 * np.pi * y / 0.28)
    g = 120 + 45 * np.sin(2 * np.pi * (x + y) / 0.4) + 30 * np.cos(2 * np.pi * x / 0.22)
    b = 110 + 50 * np.cos(2 * np.pi * (x - y) / 0.3)
    return np.stack([r, g, b], -1)


def render(T_wc, gain=(1.0, 1.0, 1.0), blob=None):
    """BGR uint8 view of the wall z = WALL_Z; ``blob`` = (u, v, radius) painted dark in the image."""
    u, v = np.meshgrid(np.arange(W) + 0.0, np.arange(H) + 0.0)
    d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1) @ T_wc[:3, :3].T
    t = (WALL_Z - T_wc[2, 3]) / d[..., 2]
    p = T_wc[:3, 3] + t[..., None] * d
    rgb = pattern(p[..., 0], p[..., 1]) * np.asarray(gain)
    if blob is not None:
        rgb[(u - blob[0]) ** 2 + (v - blob[1]) ** 2 < blob[2] ** 2] = (20, 200, 30)
    return np.clip(rgb[..., ::-1], 0, 255).astype(np.uint8)


def wall_points(n=60_000, seed=0):
    rng = np.random.default_rng(seed)
    xy = rng.uniform(-1.2, 1.2, (n, 2))
    return np.column_stack([xy, np.full(n, WALL_Z)])


def turned(deg, axis, t=(0, 0, 0)):
    return make_T(Rotation.from_rotvec(np.radians(deg) * np.asarray(axis, float)).as_matrix(), t)


def rot_err_deg(A, B):
    return np.degrees(Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).magnitude())


def pixel_err(T_a, T_b, pts):
    """Per-point pixel distance between the projections of ``pts`` in two poses (points in view of b)."""
    def proj(T):
        pc = (pts - T[:3, 3]) @ T[:3, :3]
        return pc[:, :2] / pc[:, 2:] * K[0, 0] + K[:2, 2]
    pb = proj(T_b)
    inside = (pb[:, 0] >= 0) & (pb[:, 0] < W) & (pb[:, 1] >= 0) & (pb[:, 1] < H)
    return np.linalg.norm(proj(T_a)[inside] - pb[inside], axis=1)


def test_refine_frame_recovers_a_small_pose_error():
    true = turned(0.8, [0.3, 1, 0.2], [0.01, -0.005, 0.0])
    pts = wall_points()
    val = pattern(pts[:, 0], pts[:, 1]) @ np.array([0.299, 0.587, 0.114])
    img = grey(render(true), DEV)
    T, rep = refine_frame(torch.as_tensor(pts, dtype=torch.float32), torch.as_tensor(val, dtype=torch.float32),
                          img, np.eye(4), K)
    assert rep is not None
    assert rot_err_deg(np.eye(4), true) > 0.75
    assert rot_err_deg(T, true) < 0.1


def test_refine_frame_leaves_a_frame_that_sees_nothing():
    pts = wall_points() * np.array([1, 1, -1])  # behind the camera
    T, rep = refine_frame(torch.as_tensor(pts, dtype=torch.float32), torch.full((len(pts),), 100.0),
                          grey(render(np.eye(4)), DEV), np.eye(4), K)
    assert rep is None and np.allclose(T, np.eye(4))


def test_align_keyframes_pulls_a_misplaced_frame_onto_the_others():
    poses = [turned(a, [0, 1, 0], [x, 0, 0]) for a, x in [(-3, -0.1), (0, 0), (3, 0.1), (1.5, 0.05)]]
    kf = [Keyframe(render(T), T, 1.0) for T in poses]
    kf[3] = Keyframe(kf[3].bgr, kf[3].T_wc @ turned(0.7, [1, 0, 0]), 1.0)  # its pose is 0.7 deg off
    pts = wall_points()
    assert np.median(pixel_err(kf[3].T_wc, poses[3], pts)) > 3  # 0.7 deg at 2 m
    out, rep = align_keyframes(torch.as_tensor(pts, dtype=torch.float32), kf, K, rounds=2)
    # On one flat wall a small turn and a small shift look the same, so judge where the wall lands.
    for i in range(4):
        assert np.median(pixel_err(out[i].T_wc, poses[i], pts)) < 0.5


def test_solve_gains_recovers_exposure_and_white_balance():
    poses = [turned(a, [0, 1, 0]) for a in (-2, 0, 2)]
    gains = [(1.0, 1.0, 1.0), (1.25, 1.0, 0.8), (0.7, 0.7, 0.7)]
    kf = [Keyframe(render(T, g), T, 1.0) for T, g in zip(poses, gains)]
    g = solve_gains(torch.as_tensor(wall_points(), dtype=torch.float32), kf, K).numpy()
    rel = g / g[0]
    assert np.allclose(rel[1], gains[1], atol=0.04)
    assert np.allclose(rel[2], gains[2], atol=0.04)


def test_face_edges_finds_shared_edges():
    faces = np.array([[0, 1, 2], [2, 1, 3], [4, 5, 6]])
    assert sorted(sorted(e) for e in bestview.face_edges(faces).tolist()) == [[0, 1]]


def wall_mesh(n=24, size=1.0):
    g = np.linspace(-size / 2, size / 2, n + 1)
    x, y = np.meshgrid(g, g)
    verts = np.column_stack([x.ravel(), y.ravel(), np.full(x.size, WALL_Z)])
    i = np.arange(n)[:, None] * (n + 1) + np.arange(n)[None]
    i = i.ravel()
    faces = np.concatenate([np.column_stack([i, i + 1, i + n + 1]), np.column_stack([i + 1, i + n + 2, i + n + 1])])
    return verts, faces


def test_best_view_colours_are_sharp_and_ignore_a_one_view_occluder():
    verts, faces = wall_mesh()
    side, rc = texture.atlas_layout(len(faces))
    xyz, _ = texture.texel_positions(verts, faces, side, rc)
    _, bary = texture.texel_barycentrics()
    poses = [turned(a, [0, 1, 0], [x, 0, 0]) for a, x in [(-4, -0.15), (0, 0), (4, 0.15), (2, 0.07)]]
    # The straight-on frame (the best view for most triangles) has a blob in front of the wall.
    kf = [Keyframe(render(T, blob=(160, 120, 30) if i == 1 else None), T, 1.0) for i, T in enumerate(poses)]
    rgb, seen, stats = bestview.best_view_colours(verts, faces, np.tile([0, 0, -1.0], (len(faces), 1)), xyz, bary,
                                                  kf, torch.ones((len(kf), 3)), K, dev=DEV)
    assert seen.mean() > 0.95
    truth = pattern(xyz[:, 0], xyz[:, 1])
    err = np.abs(rgb.astype(float) - np.clip(truth, 0, 255)).mean(1)
    assert np.median(err[seen]) < 4
    near_blob = (np.abs(xyz[:, 0]) < 0.12) & (np.abs(xyz[:, 1]) < 0.12)
    assert np.percentile(err[near_blob & seen], 95) < 15  # the blob's green is not in the texture


def test_apply_corrections_interpolates_between_keyframe_times():
    before = [Keyframe(None, turned(0, [0, 1, 0], [x, 0, 0]), 1.0, t) for x, t in [(0, 0.0), (1, 1.0)]]
    after = [replace(before[0], T_wc=before[0].T_wc @ turned(1.0, [0, 1, 0])),
             replace(before[1], T_wc=before[1].T_wc @ turned(3.0, [0, 1, 0], [0.01, 0, 0]))]
    stamps, cams, D = viewalign.corrections(before, after)
    mid = Keyframe(None, turned(0, [0, 1, 0], [0.5, 0, 0]), 1.0, 0.5)
    late = Keyframe(None, np.eye(4), 1.0, 5.0)  # past the last aligned time: its correction
    out = viewalign.apply_corrections([mid, late] + before, stamps, D, cams)
    assert np.isclose(rot_err_deg(mid.T_wc, out[0].T_wc), 2.0, atol=1e-6)
    assert np.allclose(np.linalg.inv(mid.T_wc) @ out[0].T_wc[:, 3], [0.005, 0, 0, 1], atol=1e-9)
    assert np.isclose(rot_err_deg(late.T_wc, out[1].T_wc), 3.0, atol=1e-6)
    assert all(np.allclose(o.T_wc, a.T_wc) for o, a in zip(out[2:], after))


def test_thin_keeps_frames_that_moved_or_turned_enough():
    kf = [Keyframe(None, turned(a, [0, 1, 0], [x, 0, 0]), 1.0, i) for i, (a, x) in
          enumerate([(0, 0), (0, 0.05), (0, 0.11), (5, 0.12), (9, 0.12)])]
    assert viewalign.thin(kf, 0.1, 8.0) == [0, 2, 4]


def test_align_with_cache_saves_reuses_and_ignores_a_stale_file(tmp_path, monkeypatch):
    kf = [Keyframe(np.zeros((H, W, 3), np.uint8), turned(0, [0, 1, 0], [0.2 * i, 0, 0]), 1.0, float(i))
          for i in range(4)]
    calls = []

    def fake_align(xyz, sub, K, max_depth=15.0):
        calls.append(len(sub))
        return [replace(f, T_wc=f.T_wc @ turned(1.0, [1, 0, 0])) for f in sub], {}
    monkeypatch.setattr(viewalign, "align_keyframes", fake_align)
    cache = tmp_path / "camera_align.npz"
    out, rep = viewalign.align_with_cache(None, kf, K, cache=cache, key="a")
    assert calls == [4] and cache.exists() and "saved" in rep
    out2, rep2 = viewalign.align_with_cache(None, kf, K, cache=cache, key="a")
    assert calls == [4] and "reused" in rep2
    assert all(np.allclose(a.T_wc, b.T_wc) for a, b in zip(out, out2))
    viewalign.align_with_cache(None, kf, K, cache=cache, key="b")  # trajectory changed: align again
    assert calls == [4, 4]
    wide = [replace(f, src=np.zeros((H, 2 * W, 3), np.uint8), hw=(H, 2 * W)) for f in kf]
    viewalign.align_with_cache(None, wide, K, cache=cache, key="b")  # saved from smaller images
    assert calls == [4, 4, 4]


def test_rig_lists_its_cameras(tmp_path):
    from dt_pipeline.rig import Rig
    p = tmp_path / "rig.yaml"
    p.write_text("T_lidar_camera_optical: {xyz: [0.1, 0, 0], rpy: [0, 0, 0]}\ncamera_time_offset: 0.02\n")
    (c,) = Rig.load(p).cameras  # no list: the one ZED camera
    assert c.name == "front" and np.allclose(c.T_lidar_optical[:3, 3], [0.1, 0, 0]) and c.time_offset == 0.02
    p.write_text("camera_time_offset: 0.02\ncameras: [{name: a, T_lidar_camera_optical: {xyz: [1, 0, 0], rpy: [0, 0, 0]},"
                 " image_topic: /a/img, info_topic: /a/info}, {name: b, T_lidar_camera_optical: {xyz: [2, 0, 0],"
                 " rpy: [0, 0, 0]}, image_topic: /b/img, info_topic: /b/info, time_offset: 0.5}]\n")
    a, b = Rig.load(p).cameras
    assert (a.name, a.image_topic, a.time_offset) == ("a", "/a/img", 0.02)
    assert (b.name, b.info_topic, b.time_offset) == ("b", "/b/info", 0.5) and b.T_lidar_optical[0, 3] == 2


def test_apply_corrections_keeps_cameras_apart():
    kf = [Keyframe(None, np.eye(4), 1.0, t, cam) for cam in (0, 1) for t in (0.0, 1.0)]
    after = [replace(f, T_wc=f.T_wc @ turned(1.0 if f.cam == 0 else -2.0, [0, 1, 0])) for f in kf]
    stamps, cams, D = viewalign.corrections(kf, after)
    probe = [Keyframe(None, np.eye(4), 1.0, 0.5, 0), Keyframe(None, np.eye(4), 1.0, 0.5, 1),
             Keyframe(None, np.eye(4), 1.0, 0.5, 2)]  # camera 2 was never aligned: unchanged
    out = viewalign.apply_corrections(probe, stamps, D, cams)
    assert np.isclose(rot_err_deg(np.eye(4), out[0].T_wc), 1.0) and np.isclose(rot_err_deg(np.eye(4), out[1].T_wc), 2.0)
    assert np.allclose(out[2].T_wc, np.eye(4))
