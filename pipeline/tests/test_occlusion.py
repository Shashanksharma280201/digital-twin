"""A camera must not see (or colour) points on the far side of a wall."""
import numpy as np
import torch

from dt_pipeline import gpu


def test_wall_hides_points_behind_it():
    # 4 x 4 m wall 2 m in front of an OpenCV camera at the origin (looking along +z).
    verts = np.array([[-2, -2, 2], [2, -2, 2], [2, 2, 2], [-2, 2, 2]], float)
    faces = np.array([[0, 1, 2], [0, 2, 3]])
    K = np.array([[300.0, 0, 160], [0, 300.0, 120], [0, 0, 1]])
    occ = gpu.MeshDepth(verts, faces)
    dz = occ(np.eye(4), K, 320, 240, torch.device("cpu"))
    assert torch.allclose(dz[torch.isfinite(dz)], torch.tensor(2.0), atol=1e-4)
    # in front of the wall, on it, and 12 cm behind it (a thin partition), all on the image centre
    pts = torch.tensor([[0.1, 0.0, 1.5], [0.0, 0.1, 2.0], [0.0, 0.0, 2.12]])
    u, v, z = gpu.project(pts, np.eye(4), K)
    idx = gpu.visible(u, v, z, 320, 240, 15.0, depth=dz, step=occ.step)[0]
    assert sorted(idx.tolist()) == [0, 1]
