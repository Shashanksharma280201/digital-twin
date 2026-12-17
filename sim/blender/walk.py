"""Operator walk with the handheld device (design §5, walk).

blender -b --factory-startup -P sim/blender/walk.py -- --out RUN --variant day1 [--duration 90] [--seed 3]

Loop: start outside the building, enter on the south side, cross the ground floor,
exit east, pass the excavation and return near the start (loop closure).
Writes RUN/trajectory.csv (t,x,y,z,qx,qy,qz,qw of base_link, 1 kHz) and
RUN/world/walk_preview_<variant>.blend (world + animated device + follow camera).
Clearance against both world variants is checked; the script fails on collisions.
"""
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import bpy  # noqa: E402
import numpy as np  # noqa: E402
from mathutils import Matrix, Quaternion, Vector  # noqa: E402
from mathutils.bvhtree import BVHTree  # noqa: E402

import common as C  # noqa: E402

RATE = 1000
WAYPOINTS = [(-20.0, -12.0), (-14.0, -9.5), (-9.0, -7.5), (-9.0, -1.0), (-8.0, 5.0), (-2.0, 5.2),
             (4.0, 4.8), (10.0, 5.0), (15.0, 4.5), (15.5, -1.0), (13.4, -3.4), (12.9, -6.0), (11.0, -9.5),
             (2.0, -10.5), (-8.0, -11.0), (-16.0, -12.5), (-19.5, -12.3)]
HOLD_HEIGHT = 1.25      # base_link (grip) above ground
STATIC_START = 3.0
STATIC_END = 2.0
RAMP = 2.0
CLEARANCE = 0.35


def smooth_path(points, step=0.05, sigma=1.0):
    """Densely sampled polyline -> Gaussian-smoothed, arc-length parametrised (s, xy)."""
    pts = np.asarray(points, float)
    dense = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(int(np.linalg.norm(b - a) / step), 1)
        dense += [a + (b - a) * (k / n) for k in range(1, n + 1)]
    dense = np.array(dense)
    k = int(3 * sigma / step)
    w = np.exp(-0.5 * (np.arange(-k, k + 1) * step / sigma) ** 2)
    w /= w.sum()
    padded = np.vstack([np.repeat(dense[:1], k, 0), dense, np.repeat(dense[-1:], k, 0)])
    sm = np.stack([np.convolve(padded[:, i], w, mode="valid") for i in range(2)], 1)
    seg = np.linalg.norm(np.diff(sm, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    return s, sm


def bandlimited_noise(rng, n, lo, hi, rms):
    x = rng.standard_normal(n)
    f = np.fft.rfftfreq(n, 1.0 / RATE)
    X = np.fft.rfft(x)
    X[(f < lo) | (f > hi)] = 0
    y = np.fft.irfft(X, n)
    return y * (rms / (y.std() + 1e-12))


def lowpass(x, seconds):
    k = max(int(seconds * RATE), 1)
    w = np.ones(k) / k
    padded = np.concatenate([np.repeat(x[:1], k), x, np.repeat(x[-1:], k)])
    return np.convolve(padded, w, mode="same")[k:-k]


def world_bvh(run, variant):
    d = np.load(run / "world" / f"mesh_{variant}.npz")
    V = d["vertices"].astype(np.float64)
    F = d["triangles"]
    return BVHTree.FromPolygons([tuple(v) for v in V], [tuple(f) for f in F], all_triangles=True)


def ground_height(bvh, x, y):
    hit = bvh.ray_cast(Vector((x, y, 1.6)), Vector((0, 0, -1)), 10.0)
    return hit[0].z if hit[0] is not None else 0.0


def hand_attitude(t, yaw, gait, ramp, phase, rng, pitch0=math.radians(-3.0)):
    """Quaternions (x, y, z, w) for a hand-held device: heading ``yaw`` plus gait sway,
    slow wrist drift and 4-12 Hz tremor (scaled down when standing still)."""
    n = len(t)
    yaw = yaw + math.radians(2.0) * np.sin(phase / 2) * gait
    pitch = pitch0 + math.radians(2.0) * np.sin(2 * math.pi * 0.07 * t + 1.0)
    roll = math.radians(1.5) * np.sin(2 * math.pi * 0.11 * t + 2.0)
    tremor_scale = 0.3 + 0.7 * ramp  # continuous at walk start/stop
    yaw = yaw + np.radians(bandlimited_noise(rng, n, 4.0, 12.0, 0.12)) * tremor_scale
    pitch = pitch + np.radians(bandlimited_noise(rng, n, 4.0, 12.0, 0.15)) * tremor_scale
    roll = roll + np.radians(bandlimited_noise(rng, n, 4.0, 12.0, 0.15)) * tremor_scale
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return np.stack([qx, qy, qz, qw], 1)


def generate(duration, seed, bvh, waypoints=WAYPOINTS, v_range=(0.8, 1.5), pan_times=None, sigma=1.0):
    rng = np.random.default_rng(seed)
    s_path, xy = smooth_path(waypoints, sigma=sigma)
    L = s_path[-1]
    walk_time = duration - STATIC_START - STATIC_END
    v = L / (walk_time - RAMP)  # trapezoid speed profile
    if not v_range[0] <= v <= v_range[1]:
        raise SystemExit(f"[walk] path {L:.1f} m needs {v:.2f} m/s for {duration}s; adjust --duration")
    n = int(duration * RATE) + 1
    t = np.arange(n) / RATE
    tw = np.clip(t - STATIC_START, 0, walk_time)
    # Speed with slow variation; trapezoid ramps at both ends.
    speed = v * (1 + 0.08 * np.sin(2 * math.pi * 0.05 * t + rng.uniform(0, 6)))
    ramp = np.clip(np.minimum(tw / RAMP, (walk_time - tw) / RAMP), 0, 1)
    ramp = 0.5 - 0.5 * np.cos(math.pi * ramp)
    walking = (t > STATIC_START) & (t < STATIC_START + walk_time)
    vel = np.where(walking, speed * ramp, 0.0)
    s = np.cumsum(vel) / RATE
    s *= L / s[-1]
    px = np.interp(s, s_path, xy[:, 0])
    py = np.interp(s, s_path, xy[:, 1])
    # The polyline is piecewise linear; smooth it in time so accelerations stay physical.
    px = lowpass(lowpass(px, 0.25), 0.25)
    py = lowpass(lowpass(py, 0.25), 0.25)
    tang = np.gradient(xy, axis=0)
    yaw_path = np.unwrap(np.arctan2(tang[:, 1], tang[:, 0]))
    yaw = lowpass(lowpass(np.interp(s, s_path, yaw_path), 1.5), 1.5)

    gait = ramp * walking
    phase = 2 * math.pi * 1.9 * t
    left = np.stack([-np.sin(yaw), np.cos(yaw)], 1)
    sway = 0.02 * np.sin(phase / 2) * gait
    px += left[:, 0] * sway
    py += left[:, 1] * sway
    ground = np.array([ground_height(bvh, x, y) for x, y in zip(px[::100], py[::100])])
    ground = lowpass(np.interp(t, t[::100], ground), 0.5)
    pz = ground + HOLD_HEIGHT + 0.025 * np.sin(phase) * gait + 0.01 * np.sin(2 * math.pi * 0.13 * t)

    # Slow look-around pans while walking.
    pans = np.zeros(n)
    for tc, amp in (pan_times or ((18.0, 0.6), (37.0, -0.7), (55.0, 0.5), (72.0, -0.5))):
        if tc < duration - 6:
            pans += amp * np.exp(-0.5 * ((t - tc) / 1.6) ** 2)
    q = hand_attitude(t, yaw + pans, gait, ramp, phase, rng)
    return t, np.stack([px, py, pz], 1), q, L, v


def generate_room(seed, bvh, loops=2, speed=0.45):
    """Indoor capture: ``loops`` laps around the table (room.ROOM_WALK) at a slow walking pace, with
    a few glances to the side (as an operator looks at the walls), starting and ending at the same
    spot, still, for loop closure."""
    import room
    pts = room.ROOM_WALK[:-1] * loops + [room.ROOM_WALK[-1]]
    s_path, _ = smooth_path(pts, sigma=0.35)
    duration = STATIC_START + STATIC_END + s_path[-1] / speed + RAMP
    # Glances (s, rad): +left / -right, spread over both laps, kept short like a real look-around.
    pans = [(t, a) for t, a in ((12.0, 0.7), (24.0, -0.6), (35.0, 0.8), (47.0, -0.7), (58.0, 0.6),
                                (68.0, -0.8)) if t < duration - 6]
    t, xyz, q, L, v = generate(duration, seed, bvh, pts, (0.2, 0.8), pans, sigma=0.35)
    return t, xyz, q, L, v, duration


def _smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def generate_room_full(seed, bvh, speed=0.4, spin_time=16.0):
    """Full-coverage indoor capture: every surface floor to ceiling, from every side.

    Three laps around the table (room.ROOM_WALK), each held differently:
      lap 1  tilted down ~35 deg (floor, table top, chair seats, sofa, low furniture)
      lap 2  slow nodding between ~30 deg down and ~30 deg up, and at each of the four corners the
             operator stops and turns a full 360 deg on the spot while nodding
      lap 3  level, with glances to the walls (+/-70 deg)
    Starts and ends at the same spot, still, for loop closure. Turn and nod rates stay below
    ~35 deg/s, like a careful hand-held scan."""
    import room
    rng = np.random.default_rng(seed)
    W = room.ROOM_WALK
    pts = W[:-1] * 3 + [W[-1]]
    s_path, xy = smooth_path(pts, sigma=0.35)
    L = s_path[-1]
    lap = L / 3
    # Corner stops on lap 2: the path points nearest the room corners' waypoints.
    corners = [(5.7, 1.45), (5.6, 4.3), (1.35, 4.25), (1.25, 2.8)]
    stops = []
    for cx, cy in corners:
        idx = np.where((s_path > lap) & (s_path < 2 * lap))[0]
        j = idx[np.argmin(np.hypot(xy[idx, 0] - cx, xy[idx, 1] - cy))]
        stops.append(s_path[j])
    stops.sort()

    # Arc length over time: cosine-ramped walks between pauses (start, corner spins, end).
    dt = 1.0 / RATE
    s_parts, spin_parts, walk_parts = [np.zeros(int(STATIC_START * RATE))], [], []
    spin_parts.append(np.zeros(len(s_parts[0])))
    walk_parts.append(np.zeros(len(s_parts[0])))
    marks = [0.0] + stops + [L]
    for k in range(len(marks) - 1):
        d = marks[k + 1] - marks[k]
        T = d / speed + RAMP
        tt = np.arange(0, T, dt)
        # Trapezoid speed with cosine ramps; integrate and rescale to exactly d.
        r = _smoothstep(np.minimum(tt / RAMP, (T - tt) / RAMP))
        seg = np.cumsum(r) * dt
        seg = marks[k] + seg * d / seg[-1]
        s_parts.append(seg)
        spin_parts.append(np.full(len(tt), 2 * math.pi * k))  # heading after k full turns
        walk_parts.append(r)
        if k < len(stops):  # spin on the spot at this corner
            ts = np.arange(0, spin_time, dt)
            s_parts.append(np.full(len(ts), marks[k + 1]))
            spin_parts.append(2 * math.pi * (k + _smoothstep((ts - 0.5) / (spin_time - 1.0))))
            walk_parts.append(np.zeros(len(ts)))
    tail = int(STATIC_END * RATE)
    s_parts.append(np.full(tail, L)); walk_parts.append(np.zeros(tail))
    spin_parts.append(np.full(tail, 2 * math.pi * len(stops)))
    s = np.concatenate(s_parts)
    walk = np.concatenate(walk_parts)
    spin = np.concatenate(spin_parts)  # continuous: each corner adds one full turn
    spinning = np.gradient(spin) != 0
    n = len(s)
    t = np.arange(n) / RATE
    duration = t[-1]

    px = lowpass(lowpass(np.interp(s, s_path, xy[:, 0]), 0.25), 0.25)
    py = lowpass(lowpass(np.interp(s, s_path, xy[:, 1]), 0.25), 0.25)
    tang = np.gradient(xy, axis=0)
    yaw_path = np.unwrap(np.arctan2(tang[:, 1], tang[:, 0]))
    yaw = lowpass(lowpass(np.interp(s, s_path, yaw_path), 1.5), 1.5)

    gait = walk
    phase = 2 * math.pi * 1.9 * t
    left = np.stack([-np.sin(yaw), np.cos(yaw)], 1)
    sway = 0.02 * np.sin(phase / 2) * gait
    px += left[:, 0] * sway
    py += left[:, 1] * sway
    ground = np.array([ground_height(bvh, x, y) for x, y in zip(px[::100], py[::100])])
    ground = lowpass(np.interp(t, t[::100], ground), 0.5)
    pz = ground + HOLD_HEIGHT + 0.025 * np.sin(phase) * gait + 0.01 * np.sin(2 * math.pi * 0.13 * t)

    # Pitch (+ = device looks down) by lap, blended smoothly between laps.
    which = s / lap
    w1 = 1 - _smoothstep((which - 0.95) / 0.1)          # lap 1
    w3 = _smoothstep((which - 1.95) / 0.1)              # lap 3
    w2 = 1 - w1 - w3                                     # lap 2
    nod = math.radians(30) * np.sin(2 * math.pi * t / 7.0)
    pitch = w1 * math.radians(35) + w2 * nod + w3 * math.radians(-3)
    pitch = lowpass(pitch, 0.5)

    # Lap 3: glances at the walls (left/right, both sides of the table loop).
    pans = np.zeros(n)
    t3 = t[np.argmax(which > 2.0)]
    t_end = duration - STATIC_END - 3
    for k, tc in enumerate(np.linspace(t3 + 3, t_end - 2, 6)):
        pans += (1.1 if k % 2 == 0 else -1.1) * np.exp(-0.5 * ((t - tc) / 2.5) ** 2)

    ramp = lowpass(np.clip(walk + spinning, 0, 1).astype(float), 0.5)  # no step in tremor level
    q = hand_attitude(t, yaw + pans + spin, gait, ramp, phase, rng, pitch0=pitch)
    xyz = np.stack([px, py, pz], 1)
    v = L / max(1e-6, (walk > 0.5).sum() / RATE)
    return t, xyz, q, L, v, duration


def floor_below(bvh, x, y, z_hint):
    """Height of the floor under (x, y), searching down from 1 m above ``z_hint`` (multi-storey)."""
    hit = bvh.ray_cast(Vector((x, y, z_hint + 1.0)), Vector((0, 0, -1)), 4.0)
    return hit[0].z if hit[0] is not None else z_hint


# Random routes (walk.py --route random): the operator wanders the house differently every walk.
GRID = 0.1                      # free-space grid cell (m)
FLOORS = (0.0, 3.0)             # ground floor, first floor (house.H1)
INSIDE = (0.35, 9.65, 0.35, 7.65)
STAIR_UP = [(1.5, 0.66), (0.73, 0.66), (0.73, 1.1), (0.73, 3.0), (0.73, 5.0), (0.73, 5.9)]
STAIR_FOOT = (2.4, 0.85)        # ground-floor end of the stair approach
STAIR_HEAD = (1.35, 6.5)        # first-floor end


def free_space(bvh, floor_z, stair_zone, free_d=0.40, step_tol=0.08, pad=0.35):
    """Walkable cells of one floor: flat floor at ``floor_z`` under the cell and around it (nothing
    lying there), and nothing within ``free_d`` of the device (1.25 m) or the arm (0.85 m)."""
    x0, x1, y0, y1 = INSIDE
    xs = np.arange(x0, x1 + 1e-6, GRID)
    ys = np.arange(y0, y1 + 1e-6, GRID)
    clear = np.zeros((len(xs), len(ys)))
    flat = np.zeros((len(xs), len(ys)), bool)
    zx0, zx1, zy0, zy1 = stair_zone
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            if zx0 - 0.2 < x < zx1 + 0.2 and zy0 < y < zy1:
                continue
            hit = bvh.ray_cast(Vector((x, y, floor_z + 1.0)), Vector((0, 0, -1)), 1.3)
            if hit[0] is None or abs(hit[0].z - floor_z) > step_tol:
                continue
            flat[i, j] = True
            d = min(bvh.find_nearest(Vector((x, y, floor_z + h)), 2.0)[3] or 2.0 for h in (HOLD_HEIGHT, 0.85))
            clear[i, j] = d
    # Anything on the floor (bricks, bags, piles) blocks a radius around it: the operator's feet.
    r = int(round(pad / GRID))
    blocked = ~flat
    grown = blocked.copy()
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            if di * di + dj * dj <= r * r:
                grown |= np.roll(np.roll(blocked, di, 0), dj, 1)
    clear[grown] = 0.0
    clear[clear < free_d] = 0.0
    return xs, ys, clear


def _cell(xs, ys, p):
    return int(round((p[0] - xs[0]) / GRID)), int(round((p[1] - ys[0]) / GRID))


def _nearest_free(clear, c):
    free = np.argwhere(clear > 0)
    k = np.argmin(((free - np.array(c)) ** 2).sum(1))
    return tuple(free[k])


def _reachable(clear, start):
    seen = np.zeros(clear.shape, bool)
    stack = [start]
    seen[start] = True
    while stack:
        i, j = stack.pop()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < clear.shape[0] and 0 <= b < clear.shape[1] and not seen[a, b] and clear[a, b] > 0:
                seen[a, b] = True
                stack.append((a, b))
    return seen


def astar(clear, a, b):
    """8-connected A* that prefers the middle of corridors and doorways (cost rises near walls)."""
    import heapq
    pen = 1.0 + 3.0 * np.clip(0.9 - clear, 0, None)
    best = {a: 0.0}
    prev = {}
    heap = [(0.0, a)]
    while heap:
        _, c = heapq.heappop(heap)
        if c == b:
            break
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if not di and not dj:
                    continue
                n = (c[0] + di, c[1] + dj)
                if not (0 <= n[0] < clear.shape[0] and 0 <= n[1] < clear.shape[1]) or clear[n] <= 0:
                    continue
                g = best[c] + math.hypot(di, dj) * pen[n]
                if g < best.get(n, 1e18):
                    best[n] = g
                    prev[n] = c
                    heapq.heappush(heap, (g + math.hypot(n[0] - b[0], n[1] - b[1]), n))
    path = [b]
    while path[-1] != a:
        path.append(prev[path[-1]])
    return path[::-1]


def _pick_goals(rng, clear, reach, n, comfy=0.55):
    """``n`` goals spread over the floor: each new goal is drawn from the cells farthest from the
    ones already chosen (top third, at random), so every room gets visited but never the same way."""
    cand = np.argwhere(reach & (clear >= comfy))
    if len(cand) == 0:
        cand = np.argwhere(reach)
    goals = [cand[rng.integers(len(cand))]]
    for _ in range(n - 1):
        d = np.min([((cand - g) ** 2).sum(1) for g in goals], axis=0)
        top = np.argsort(d)[-max(1, len(cand) // 3):]
        goals.append(cand[rng.choice(top)])
    return [tuple(g) for g in goals]


def _order(rng, start, goals):
    """Greedy nearest-next with a random pick among the 2 nearest: short, but different each walk."""
    left, out, cur = list(goals), [], start
    while left:
        d = [math.dist(cur, g) for g in left]
        k = np.argsort(d)[:2]
        g = left.pop(int(rng.choice(k)) if len(k) > 1 and rng.random() < 0.35 else int(k[0]))
        out.append(g)
        cur = g
    return out


def random_tour(seed, bvh, stair_zone):
    """A HOUSE_TOUR-style route (points + ("spin", s)) drawn at random: random start in the house,
    random rooms and spots on both floors in a random order, random 360 deg stops, the stairs up
    and down, and back to the start (loop closure). Seeded, so a walk can be reproduced."""
    rng = np.random.default_rng(seed)
    grids = []
    for fz in FLOORS:
        xs, ys, clear = free_space(bvh, fz, stair_zone)
        grids.append((xs, ys, clear))
    xs0, ys0, c0 = grids[0]
    xs1, ys1, c1 = grids[1]
    foot = _nearest_free(c0, _cell(xs0, ys0, STAIR_FOOT))
    head = _nearest_free(c1, _cell(xs1, ys1, STAIR_HEAD))
    reach0, reach1 = _reachable(c0, foot), _reachable(c1, head)
    cand0 = np.argwhere(reach0 & (c0 >= 0.55))
    start = tuple(cand0[rng.integers(len(cand0))])
    g0 = _order(rng, start, _pick_goals(rng, c0, reach0, int(rng.integers(6, 9))))
    g1 = _order(rng, head, _pick_goals(rng, c1, reach1, int(rng.integers(5, 8))))
    cut = int(rng.integers(1, len(g0)))        # some ground-floor spots before going up, the rest after
    spin_at = set(rng.choice(len(g0) + len(g1), size=int(rng.integers(4, 7)), replace=False).tolist())

    def leg(grid, stops, a, idx0):
        xs, ys, clear = grid
        pts, cur = [], a
        for k, g in enumerate(stops):
            cells = astar(clear, cur, g)
            pts += [(round(xs[i], 3), round(ys[j], 3)) for i, j in cells[1:]][::3] + [(xs[g[0]], ys[g[1]])]
            if idx0 + k in spin_at:
                pts.append(("spin", float(rng.uniform(12.0, 17.0))))
            cur = g
        return pts, cur

    tour = [(xs0[start[0]], ys0[start[1]])]
    p, cur = leg(grids[0], g0[:cut], start, 0)
    tour += p
    p, _ = leg(grids[0], [foot], cur, -99)
    tour += p + [STAIR_FOOT] + STAIR_UP + [STAIR_HEAD]
    p, cur = leg(grids[1], g1, head, len(g0))
    tour += p
    p, _ = leg(grids[1], [head], cur, -99)
    tour += p + [STAIR_HEAD] + STAIR_UP[::-1] + [STAIR_FOOT]
    p, cur = leg(grids[0], g0[cut:], foot, cut)
    tour += p
    p, _ = leg(grids[0], [start], cur, -99)
    tour += p
    # Drop consecutive duplicates (a smoothing spline cannot take zero-length segments).
    out = []
    for item in tour:
        if out and not isinstance(item[0], str) and not isinstance(out[-1][0], str) and math.dist(item, out[-1]) < 1e-3:
            continue
        out.append(item)
    return out, {"start": [float(xs0[start[0]]), float(ys0[start[1]])],
                 "goals_ground": len(g0), "goals_first": len(g1), "spins": len(spin_at)}


def generate_house(seed, bvh, speed=0.35, stair_speed=0.25, tour=None):
    """Full-coverage scan of the two-storey house (house.HOUSE_TOUR): every room on both floors,
    up and down the stairs, back to the start for loop closure.

    Walking: the device nods slowly between ~25 deg up and ~35 deg down (period 8 s) and sways
    +/-35 deg left/right (period 11 s), so the upright Mid-360 and the cameras see floors, walls,
    ceilings and the clutter; at each ``("spin", s)`` stop the operator turns 360 deg on the spot
    while nodding. On the stairs the device is held steady, slightly down, at a slower pace.
    The hold height follows the floor under the operator (ground floor, stairs, first floor)."""
    import house
    rng = np.random.default_rng(seed)
    pts, spins = [], {}
    for item in (tour or house.HOUSE_TOUR):
        if isinstance(item[0], str):
            spins[len(pts) - 1] = float(item[1])
        else:
            pts.append(item)
    s_path, xy = smooth_path(pts, step=0.02, sigma=0.3)
    L = s_path[-1]
    # Arc length of each spin waypoint (nearest point on the smoothed path).
    knots = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(np.array(pts), axis=0).T))])
    knots *= L / knots[-1]
    stops = sorted((float(knots[i]), d) for i, d in spins.items())
    zx0, zx1, zy0, zy1 = house.STAIR_ZONE
    on_stair = (xy[:, 0] > zx0) & (xy[:, 0] < zx1) & (xy[:, 1] > zy0) & (xy[:, 1] < zy1)

    dt = 1.0 / RATE
    s_parts = [np.zeros(int(STATIC_START * RATE))]
    spin_parts = [np.zeros(len(s_parts[0]))]
    walk_parts = [np.zeros(len(s_parts[0]))]
    marks = [0.0] + [m for m, _ in stops] + [L]
    turns = 0
    for k in range(len(marks) - 1):
        a, b = marks[k], marks[k + 1]
        # Time per metre: slower where the path is on the stairs.
        seg = np.linspace(a, b, 400)
        stair_frac = np.interp(seg, s_path, on_stair.astype(float)).mean()
        v = speed * (1 - stair_frac) + stair_speed * stair_frac
        T = (b - a) / v + RAMP
        tt = np.arange(0, T, dt)
        r = _smoothstep(np.minimum(tt / RAMP, (T - tt) / RAMP))
        sg = np.cumsum(r) * dt
        s_parts.append(a + sg * (b - a) / sg[-1])
        spin_parts.append(np.full(len(tt), 2 * math.pi * turns))
        walk_parts.append(r)
        if k < len(stops):
            dur = stops[k][1]
            ts = np.arange(0, dur, dt)
            s_parts.append(np.full(len(ts), b))
            spin_parts.append(2 * math.pi * (turns + _smoothstep((ts - 0.5) / (dur - 1.0))))
            walk_parts.append(np.zeros(len(ts)))
            turns += 1
    tail = int(STATIC_END * RATE)
    s_parts.append(np.full(tail, L)); walk_parts.append(np.zeros(tail))
    spin_parts.append(np.full(tail, 2 * math.pi * turns))
    s, walk, spin = (np.concatenate(p) for p in (s_parts, walk_parts, spin_parts))
    spinning = np.gradient(spin) != 0
    n = len(s)
    t = np.arange(n) / RATE
    duration = t[-1]

    px = lowpass(lowpass(np.interp(s, s_path, xy[:, 0]), 0.25), 0.25)
    py = lowpass(lowpass(np.interp(s, s_path, xy[:, 1]), 0.25), 0.25)
    tang = np.gradient(xy, axis=0)
    yaw_path = np.unwrap(np.arctan2(tang[:, 1], tang[:, 0]))
    yaw = lowpass(lowpass(np.interp(s, s_path, yaw_path), 1.2), 1.2)
    stair = lowpass(np.interp(s, s_path, on_stair.astype(float)), 1.0)
    level = 1 - stair

    gait = walk
    phase = 2 * math.pi * 1.9 * t
    left = np.stack([-np.sin(yaw), np.cos(yaw)], 1)
    sway = 0.02 * np.sin(phase / 2) * gait
    px += left[:, 0] * sway
    py += left[:, 1] * sway
    # Floor under the operator, followed sample by sample so the stairs carry it up and down.
    floor, z = [], 0.0
    for x, y in zip(px[::50], py[::50]):
        z = floor_below(bvh, x, y, z)
        floor.append(z)
    floor = lowpass(np.interp(t, t[::50], np.array(floor)), 0.6)
    pz = floor + HOLD_HEIGHT + 0.025 * np.sin(phase) * gait + 0.01 * np.sin(2 * math.pi * 0.13 * t)

    nod = math.radians(5) + math.radians(30) * np.sin(2 * math.pi * t / 8.0)
    pitch = lowpass(level * nod + stair * math.radians(12), 0.5)
    look = math.radians(35) * np.sin(2 * math.pi * t / 11.0) * gait * level
    ramp = lowpass(np.clip(walk + spinning, 0, 1).astype(float), 0.5)
    q = hand_attitude(t, yaw + lowpass(look, 0.5) + spin, gait, ramp, phase, rng, pitch0=pitch)
    xyz = np.stack([px, py, pz], 1)
    v = L / max(1e-6, (walk > 0.5).sum() / RATE)
    return t, xyz, q, L, v, duration, floor


# Pillar scan: (hold height of base_link, orbit radius) per lap around the column.
ORBIT_LAPS = ((1.25, 1.2), (0.85, 1.0), (1.60, 1.4))


def generate_orbit(seed, speed=0.3, laps=ORBIT_LAPS, center=(0.0, 0.0)):
    """Close laps around one object, always facing it (the way a column is scanned by hand).

    Each lap changes height and distance so every face is seen from below, level and above;
    the walk starts and ends at the same spot, still, for loop closure. Speed is the walking
    speed along the circle (0.3 m/s ~ 14 deg/s of turning at 1.2 m).
    """
    rng = np.random.default_rng(seed)
    lap_len = np.array([2 * math.pi * r for _, r in laps])
    knots = np.concatenate([[0.0], np.cumsum(lap_len)])
    L = float(knots[-1])
    walk_time = L / speed + RAMP
    duration = STATIC_START + walk_time + STATIC_END
    n = int(duration * RATE) + 1
    t = np.arange(n) / RATE
    tw = np.clip(t - STATIC_START, 0, walk_time)
    ramp = np.clip(np.minimum(tw / RAMP, (walk_time - tw) / RAMP), 0, 1)
    ramp = 0.5 - 0.5 * np.cos(math.pi * ramp)
    walking = (t > STATIC_START) & (t < STATIC_START + walk_time)
    vel = np.where(walking, speed * ramp, 0.0)
    s = np.cumsum(vel) / RATE
    s *= L / s[-1]
    lap = np.clip(np.searchsorted(knots, s, side="right") - 1, 0, len(laps) - 1)
    theta = 2 * math.pi * (s - knots[lap]) / lap_len[lap] + 2 * math.pi * lap
    # Height and radius ease from one lap's values to the next over the first quarter of a lap.
    hs = np.array([h for h, _ in laps])
    rs = np.array([r for _, r in laps])
    frac = np.clip((s - knots[lap]) / (0.25 * lap_len[lap]), 0, 1)
    ease = 0.5 - 0.5 * np.cos(math.pi * frac)
    prev = np.maximum(lap - 1, 0)
    r = rs[prev] + (rs[lap] - rs[prev]) * ease
    hold = hs[prev] + (hs[lap] - hs[prev]) * ease
    # ...and over the last quarter of the final lap back to the start, so the scan ends where it began.
    last = lap == len(laps) - 1
    back = np.clip((s - (knots[-1] - 0.25 * lap_len[-1])) / (0.25 * lap_len[-1]), 0, 1)
    back = np.where(last, 0.5 - 0.5 * np.cos(math.pi * back), 0.0)
    r = r + (rs[0] - r) * back
    hold = hold + (hs[0] - hold) * back
    r, hold = lowpass(r, 0.5), lowpass(hold, 0.5)
    px = center[0] + r * np.cos(theta)
    py = center[1] + r * np.sin(theta)
    yaw = theta + math.pi  # facing the column
    gait = ramp * walking
    phase = 2 * math.pi * 1.9 * t
    pz = hold + 0.02 * np.sin(phase) * gait + 0.01 * np.sin(2 * math.pi * 0.13 * t)
    # Aim halfway toward the column's middle (1.4 m): nose up on the low lap, down on the high
    # one (a positive pitch about +y points the device's x axis down).
    pitch0 = 0.5 * np.arctan2(hold - 1.4, r) + math.radians(-3.0)
    q = hand_attitude(t, yaw, gait, ramp, phase, rng, pitch0=pitch0)
    return t, np.stack([px, py, pz], 1), q, L, speed, duration


def check_clearance(bvhs, xyz, floor=None):
    """Device (and the hand/arm below it) at least CLEARANCE from anything above the floor.
    ``floor``: floor height per sample (multi-storey walks); default ground at z = 0, and the
    point 0.8 m below the device is then checked too (legs are not modelled on stairs)."""
    bad = []
    drops = (0.0, -0.4, -0.8) if floor is None else (0.0, -0.4)
    for i in range(0, len(xyz), 200):
        x, y, z = xyz[i]
        fz = 0.0 if floor is None else floor[i]
        for name, bvh in bvhs.items():
            for dz in drops:
                p = Vector((x, y, z + dz))
                loc, _, _, dist = bvh.find_nearest(p, 2.0)
                if loc is not None and dist < CLEARANCE and loc.z > fz + 0.15:
                    bad.append((i / RATE, name, round(dist, 2), tuple(round(c, 1) for c in loc)))
    return bad


def write_preview(run, variant, t, xyz, q, profile):
    bpy.ops.wm.open_mainfile(filepath=str(run / "world" / f"world_{variant}.blend"))
    with bpy.data.libraries.load(str(run / "device" / f"device_{profile}.blend")) as (src, dst):
        dst.collections = ["DT_device"]
    col = dst.collections[0]
    bpy.context.scene.collection.children.link(col)
    root = bpy.data.objects["DT1"]
    root.rotation_mode = "QUATERNION"
    scene = bpy.context.scene
    fps = 25
    scene.render.fps = fps
    step = RATE // fps
    scene.frame_start, scene.frame_end = 1, len(t[::step])
    for f, i in enumerate(range(0, len(t), step), start=1):
        root.location = xyz[i]
        root.rotation_quaternion = Quaternion((q[i, 3], q[i, 0], q[i, 1], q[i, 2]))
        root.keyframe_insert("location", frame=f)
        root.keyframe_insert("rotation_quaternion", frame=f)
    # Third-person follow camera (child of the device, behind and above).
    cam = bpy.data.objects.new("FollowCam", bpy.data.cameras.new("FollowCam"))
    scene.collection.objects.link(cam)
    cam.parent = root
    cam.location = (-2.6, -0.9, 1.1)
    cam.rotation_mode = "XYZ"
    d = Vector((0.6, 0.0, 0.1)) - Vector(cam.location)
    cam.rotation_euler = d.to_track_quat("-Z", "Z").to_euler()
    cam.data.lens = 22
    scene.camera = cam
    out = run / "world" / f"walk_preview_{variant}.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(out))
    return out


def main():
    args = C.parse_args(lambda p: (
        p.add_argument("--out", required=True),
        p.add_argument("--variant", default="day1", choices=["day1", "day2", "pillar", "room", "house"]),
        p.add_argument("--duration", type=float, default=90.0),
        p.add_argument("--speed", type=float, default=0.3, help="pillar orbit walking speed (m/s)"),
        p.add_argument("--seed", type=int, default=None,
                       help="random seed; default: a new one every walk (saved in walk.json)"),
        p.add_argument("--route", default="random", choices=["random", "tour"],
                       help="house: a new random route every walk (random) or the fixed HOUSE_TOUR"),
        p.add_argument("--pattern", default="loops", choices=["loops", "full"],
                       help="room: 2 level laps (loops) or full floor-to-ceiling coverage (full)"),
        p.add_argument("--no-preview", action="store_true"),
    ))
    run = C.run_dir(args.out)
    t0 = time.time()
    if args.seed is None:
        args.seed = int.from_bytes(__import__("os").urandom(4), "little") % 1_000_000
    meta = {"variant": args.variant, "seed": args.seed}
    if args.variant == "pillar":
        bvhs = {"pillar": world_bvh(run, "pillar")}
        t, xyz, q, L, v, args.duration = generate_orbit(args.seed, args.speed)
    elif args.variant == "house":
        import house
        bvhs = {"house": world_bvh(run, "house")}
        tries = 1 if args.route == "tour" else 6
        for k in range(tries):
            seed = args.seed + 7919 * k
            tour, info = (None, {}) if args.route == "tour" else random_tour(seed, bvhs["house"], house.STAIR_ZONE)
            t, xyz, q, L, v, args.duration, floor = generate_house(seed, bvhs["house"], tour=tour)
            bad = check_clearance(bvhs, xyz, floor)
            if not bad or k == tries - 1:
                break
            print(f"[walk] route seed {seed}: {len(bad)} clearance violations, drawing another route")
        meta.update(route=args.route, route_seed=seed, **info)
    elif args.variant == "room":
        bvhs = {"room": world_bvh(run, "room")}
        gen = generate_room_full if args.pattern == "full" else generate_room
        t, xyz, q, L, v, args.duration = gen(args.seed, bvhs["room"])
    else:
        bvhs = {v: world_bvh(run, v) for v in ("day1", "day2") if (run / "world" / f"mesh_{v}.npz").exists()}
        t, xyz, q, L, v = generate(args.duration, args.seed, bvhs[args.variant])
    if args.variant != "house":
        bad = check_clearance(bvhs, xyz, None)
    if bad:
        for b in bad[:20]:
            print("[walk] clearance violation", b)
        raise SystemExit(f"[walk] {len(bad)} clearance violations")
    with open(run / "trajectory.csv", "w") as f:
        f.write("t,x,y,z,qx,qy,qz,qw\n")
        for i in range(len(t)):
            f.write(f"{t[i]:.3f},{xyz[i, 0]:.8f},{xyz[i, 1]:.8f},{xyz[i, 2]:.8f},"
                    f"{q[i, 0]:.10f},{q[i, 1]:.10f},{q[i, 2]:.10f},{q[i, 3]:.10f}\n")
    gap = np.linalg.norm(xyz[-1] - xyz[0])
    meta.update(length_m=round(float(L), 1), duration_s=round(float(args.duration), 1))
    (run / "walk.json").write_text(__import__("json").dumps(meta, indent=1))
    print(f"[walk] {L:.1f} m at {v:.2f} m/s, {args.duration:.0f}s, start-end gap {gap:.2f} m, "
          f"checked against {sorted(bvhs)} -> {run / 'trajectory.csv'}")
    if not args.no_preview:
        profile = C.load_rig_json(run)["profile"]
        print(f"[walk] preview -> {write_preview(run, args.variant, t, xyz, q, profile)}")
    print(f"[walk] done in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
