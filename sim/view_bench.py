"""Benchmark the point-cloud viewer: load, sit idle, then orbit continuously (like dragging).

python sim/view_bench.py CLOUD.ply [--idle 15] [--orbit 20] [--phases OUT.json]

Prints and writes the phase boundaries (seconds since start) and the frames per second while
orbiting, so ``sim/monitor.py --samples`` can be split per phase. The idle phase handles window
events only, as the viewer does when nobody touches it.
"""
import argparse
import json
import time

import numpy as np
import open3d as o3d

t0 = time.time()
ap = argparse.ArgumentParser()
ap.add_argument("cloud")
ap.add_argument("--idle", type=float, default=15.0)
ap.add_argument("--orbit", type=float, default=20.0)
ap.add_argument("--phases", default=None)
a = ap.parse_args()

pc = o3d.io.read_point_cloud(a.cloud)
vis = o3d.visualization.Visualizer()
vis.create_window("view benchmark", 1600, 900)
vis.add_geometry(pc)
opt = vis.get_render_option()
opt.point_size = 2.0
opt.background_color = np.array([0.08, 0.08, 0.1])
vis.poll_events()
vis.update_renderer()
t_loaded = time.time() - t0

end = time.time() + a.idle
while time.time() < end:
    vis.poll_events()
    time.sleep(1 / 60)
t_idle = time.time() - t0

ctr = vis.get_view_control()
frames, start = 0, time.time()
while time.time() - start < a.orbit:
    ctr.rotate(6.0, 0.0)
    vis.poll_events()
    vis.update_renderer()
    frames += 1
t_orbit = time.time() - t0
vis.destroy_window()
res = {"points": len(pc.points), "loaded_s": round(t_loaded, 2), "idle_end_s": round(t_idle, 2),
       "orbit_end_s": round(t_orbit, 2), "orbit_fps": round(frames / (t_orbit - t_idle), 1)}
print(json.dumps(res))
if a.phases:
    open(a.phases, "w").write(json.dumps(res))
