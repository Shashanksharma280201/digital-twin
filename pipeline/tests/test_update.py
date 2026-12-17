"""dtp update: ray votes tell removed / added / unseen apart."""

import numpy as np
import open3d as o3d
import pytest

from dt_pipeline import update


def _scene(mesh):
    s = o3d.t.geometry.RaycastingScene()
    s.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    return s


def _room(box_at):
    floor = o3d.geometry.TriangleMesh.create_box(8, 8, 0.02).translate((-4, -4, -0.02))
    m = floor
    if box_at is not None:
        m += o3d.geometry.TriangleMesh.create_box(0.8, 0.6, 0.5).translate((*box_at, 0.0))
    return m.subdivide_midpoint(3)


def _scans(world, origins, n=20000, seed=0):
    """Returns of a spinning sensor at each origin against ``world``."""
    rng = np.random.default_rng(seed)
    scene = _scene(world)
    for k, o in enumerate(origins):
        d = rng.normal(size=(n, 3))
        d[:, 2] = -np.abs(d[:, 2])  # look down/around at the floor and boxes
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        rays = np.hstack([np.broadcast_to(o, d.shape), d]).astype(np.float32)
        t = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
        ok = np.isfinite(t) & (t < 6.0)
        yield float(k), np.asarray(o, float), o + d[ok] * t[ok, None]


def test_moved_box_is_found_and_floor_confirmed():
    old = _room((1.0, 1.0))            # box at (1..1.8, 1..1.6)
    new_world = _room((-2.0, -1.5))     # same box, moved
    origins = [np.array([x, y, 1.2]) for x, y in ((0, 0), (0.5, -0.5), (-0.5, 0.5), (1.5, -1.0))]
    bv, bf = np.asarray(old.vertices), np.asarray(old.triangles)
    scene = _scene(old)
    v = update.cast_votes(scene, len(bf), _scans(new_world, origins), rays_per_scan=20000)
    removed, added, changes, regions = update.find_changes(bv, bf, scene, v)
    kinds = sorted(c.kind for c in changes)
    assert kinds == ["moved"], [c.json() for c in changes]
    c = changes[0]
    assert np.allclose(np.mean([c.lo, c.hi], 0)[:2], (1.4, 1.3), atol=0.25)
    assert np.allclose(np.mean([c.to_lo, c.to_hi], 0)[:2], (-1.6, -1.2), atol=0.3)
    # the floor away from the boxes is confirmed, not removed
    cent = bv[bf].mean(1)
    floor = (np.abs(cent[:, 2]) < 0.005) & (np.abs(cent[:, 0]) < 2.5) & (np.abs(cent[:, 1]) < 2.5) & \
            ~((cent[:, 0] > 0.8) & (cent[:, 0] < 2.0) & (cent[:, 1] > 0.8) & (cent[:, 1] < 1.8))
    assert np.isfinite(v.t_confirm[floor]).mean() > 0.9
    assert removed[floor].mean() < 0.01


def test_unseen_is_not_removed():
    old = _room((1.0, 1.0))
    # the new walk only looks at the far corner: the box is never looked at, so it must stay
    origins = [np.array([-3.0, -3.0, 1.2])]

    def scans():
        for t, o, p in _scans(old, origins):
            near = np.linalg.norm(p[:, :2] - o[:2], axis=1) < 1.5
            yield t, o, p[near]

    bv, bf = np.asarray(old.vertices), np.asarray(old.triangles)
    scene = _scene(old)
    v = update.cast_votes(scene, len(bf), scans(), rays_per_scan=20000)
    removed, added, changes, _ = update.find_changes(bv, bf, scene, v)
    assert changes == []
    box = bv[bf].mean(1)[:, 2] > 0.05
    assert not np.isfinite(v.t_confirm[box]).any()


@pytest.mark.parametrize("dims,expect", [(((0, 0, 0), (1, 1, 0.5)), "moved"), (((0, 0, 0), (2.5, 1, 0.5)), None)])
def test_pair_moves_needs_matching_footprint(dims, expect):
    r = update.Change("removed", [5, 5, 0], [6, 6, 0.5], 1.0, 1.0)
    a = update.Change("added", list(dims[0]), list(dims[1]), 1.0, 2.0)
    out = update.pair_moves([r, a])
    assert (expect in [c.kind for c in out]) if expect else ("moved" not in [c.kind for c in out])
