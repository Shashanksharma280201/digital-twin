"""Ground-truth images from random viewpoints, to score a coloured twin from views it was not built from.

sim/blender/bl.sh render_views.py --out RUN --variant room [--count 40] [--seed 5]

Viewpoints are drawn inside the walkable area (room variant: room.ROOM_WALK's bounding box; house:
within 1 m of the walk, on the floor under it, so both storeys are scored), at eye height, with
a random heading and a mild downward pitch; a view is kept only when the camera is at least
0.35 m from any surface and looks at something at least 1 m away. Same intrinsics as the rig
camera. Writes RUN/eval_views/%03d.png and RUN/eval_views/poses.csv
(index, then T_world_optical row-major, OpenCV optical axes).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402

import common as C  # noqa: E402


def main():
    args = C.parse_args(lambda p: (
        p.add_argument("--out", required=True),
        p.add_argument("--variant", default="room"),
        p.add_argument("--count", type=int, default=40),
        p.add_argument("--seed", type=int, default=5),
        p.add_argument("--samples", type=int, default=16),
    ))
    run = C.run_dir(args.out)
    rig = C.load_rig_json(run)
    d = np.load(run / "world" / f"mesh_{args.variant}.npz")
    bvh = BVHTree.FromPolygons([tuple(v) for v in d["vertices"].astype(float)],
                               [tuple(f) for f in d["triangles"]], all_triangles=True)
    if args.variant == "room":
        import room
        xy = np.array(room.ROOM_WALK)
        lo, hi = xy.min(0) - 0.2, xy.max(0) + 0.2
    else:
        traj = np.loadtxt(run / "trajectory.csv", delimiter=",", skiprows=1)[:, 1:4]
        lo, hi = traj[:, :2].min(0), traj[:, :2].max(0)

    rng = np.random.default_rng(args.seed)
    poses = []
    while len(poses) < args.count:
        if args.variant == "house":
            # Multi-storey: near a random point of the walk, on the floor under it (either storey).
            c = traj[rng.integers(len(traj))]
            x, y = c[:2] + rng.uniform(-1.0, 1.0, 2)
            down = bvh.ray_cast(Vector((x, y, c[2] - 0.3)), Vector((0, 0, -1)), 2.0)
            if down[0] is None:
                continue
            z = down[0].z + rng.uniform(1.1, 1.7)
        else:
            x, y = rng.uniform(lo, hi)
            z = rng.uniform(1.1, 1.7)
        p = Vector((x, y, z))
        near = bvh.find_nearest(p, 0.35)
        if near[0] is not None:
            continue
        yaw, pitch = rng.uniform(-math.pi, math.pi), math.radians(rng.uniform(-30, 8))
        fwd = Vector((math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch)))
        hit = bvh.ray_cast(p, fwd, 50.0)
        if hit[0] is None or hit[3] < 1.0:
            continue
        # Optical axes: z forward, x right, y down.
        zc = fwd
        xc = zc.cross(Vector((0, 0, 1))).normalized()
        yc = zc.cross(xc)
        R = Matrix((xc, yc, zc)).transposed()
        poses.append(Matrix.LocRotScale(p, R.to_quaternion(), None))

    bpy.ops.wm.open_mainfile(filepath=str(run / "world" / f"world_{args.variant}.blend"))
    scene = bpy.context.scene
    C.setup_eevee(scene, rig["camera"]["width"], rig["camera"]["height"], args.samples)
    cam = bpy.data.objects.new("EvalCam", bpy.data.cameras.new("EvalCam"))
    scene.collection.objects.link(cam)
    C.setup_camera(cam, rig)
    scene.camera = cam
    out = run / "eval_views"
    out.mkdir(exist_ok=True)
    with open(out / "poses.csv", "w") as f:
        for k, T in enumerate(poses):
            cam.matrix_world = T @ C.OPTICAL_TO_BLENDER_CAM
            scene.render.filepath = str(out / f"{k:03d}.png")
            bpy.ops.render.render(write_still=True)
            f.write(",".join([str(k)] + [f"{v:.9f}" for row in T for v in row]) + "\n")
    print(f"[render_views] {len(poses)} views -> {out}")


if __name__ == "__main__":
    main()
