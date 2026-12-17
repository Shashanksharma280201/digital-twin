"""Meshing tile by tile gives the same surface as meshing the whole grid at once."""
import numpy as np
import open3d as o3d
import torch

from dt_pipeline import gpu


def _room_hits(n=60_000, seed=0):
    """LiDAR hits on the inside of a 3 x 2 x 2.5 m box, all seen from (1, 1, 1.2)."""
    rng = np.random.default_rng(seed)
    d = rng.normal(size=(n, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    o = np.array([1.0, 1.0, 1.2])
    lo, hi = np.zeros(3), np.array([3.0, 2.0, 2.5])
    t = np.min(np.where(d > 0, (hi - o) / np.where(d == 0, 1, d), (lo - o) / np.where(d == 0, 1, d)), axis=1)
    return o + d * t[:, None], o


def _mesh(parts, voxel):
    off = np.cumsum([0] + [len(v) for v, _ in parts])
    v = np.concatenate([p[0] for p in parts])
    f = np.concatenate([p[1] + k for p, k in zip(parts, off)])
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(f))
    m.merge_close_vertices(voxel * 1e-3)
    m.remove_duplicated_triangles()
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    return m


def test_tiles_match_whole_grid():
    dev = torch.device("cpu")
    voxel, trunc = 0.05, 0.15
    hits, o = _room_hits()
    xyz = torch.as_tensor(hits, dtype=torch.float32)
    origin = torch.as_tensor(np.broadcast_to(o, hits.shape).copy(), dtype=torch.float32)
    lo, hi = hits.min(0) - trunc, hits.max(0) + trunc

    whole = gpu.Tsdf(lo, hi, voxel, trunc, dev)
    whole.integrate(xyz, origin)
    ref = _mesh([whole.mesh(1.0)], voxel)

    tiles = gpu.tsdf_tiles(lo, hi, voxel, max_voxels=int(np.prod(whole.dims)) // 3)
    assert len(tiles) >= 3
    parts = []
    for tlo, tdims in tiles:
        t = gpu.Tsdf(tlo, None, voxel, trunc, dev, dims=tdims)
        t.integrate(xyz, origin)
        parts.append(t.mesh(1.0))
    tiled = _mesh(parts, voxel)

    assert len(tiled.triangles) == len(ref.triangles)
    assert abs(tiled.get_surface_area() - ref.get_surface_area()) < 1e-6 * ref.get_surface_area()
    assert tiled.is_edge_manifold()  # seams welded: no open cracks along tile borders
    assert len(tiled.cluster_connected_triangles()[1]) == len(ref.cluster_connected_triangles()[1])
