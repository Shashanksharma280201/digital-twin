"""Furnished indoor room for camera / colour tests (gen_world.py --variant room).

A 7 x 5.5 m room, 2.7 m high, with detailed procedural textures so colour sharpness and coverage
can be judged: posters with small "text", a bookshelf of book spines, a whiteboard, a calendar, a
patterned rug, floorboards, fabric, cardboard boxes and a window view. Textures are generated with
numpy and packed into the .blend, so the world needs no downloads.

Layout (world frame, metres, floor at z = 0) is shared with walk.py through ROOM below: the walk
loops around the table at about 1 m from the furniture.
"""
from __future__ import annotations

import math

import bpy
import numpy as np

import common as C

ROOM = {"x": (0.0, 7.0), "y": (0.0, 5.5), "h": 2.7}
# Operator loop (base_link xy): around the table, ~0.5-1 m clear of furniture.
ROOM_WALK = [(1.3, 1.4), (3.5, 1.3), (5.7, 1.45), (5.75, 2.9), (5.6, 4.3), (3.5, 4.35), (1.35, 4.25),
             (1.25, 2.8), (1.3, 1.4)]
WALL_T = 0.12


# ------------------------------------------------------------------- image helpers

def _smooth_noise(rng, h, w, cell):
    """Value noise in 0..1 with feature size ``cell`` pixels (bilinear upsampled)."""
    gh, gw = h // cell + 2, w // cell + 2
    g = rng.random((gh, gw))
    y = np.arange(h) / cell
    x = np.arange(w) / cell
    y0, x0 = y.astype(int), x.astype(int)
    fy, fx = (y - y0)[:, None], (x - x0)[None, :]
    a = g[y0][:, x0]
    b = g[y0][:, x0 + 1]
    c = g[y0 + 1][:, x0]
    d = g[y0 + 1][:, x0 + 1]
    return a * (1 - fy) * (1 - fx) + b * (1 - fy) * fx + c * fy * (1 - fx) + d * fy * fx


def _text_block(img, rng, x0, y0, x1, y1, ink, line_h=10, gap=6):
    """Rows of short dark bars, like small printed text."""
    y = y0
    while y + line_h <= y1:
        x = x0
        while x < x1:
            wlen = int(rng.integers(8, 40))
            img[y:y + line_h - 3, x:min(x + wlen, x1)] = ink
            x += wlen + int(rng.integers(5, 10))
        y += line_h + gap


PALETTE = np.array([[0.85, 0.25, 0.20], [0.95, 0.70, 0.15], [0.20, 0.55, 0.80], [0.15, 0.60, 0.35],
                    [0.55, 0.25, 0.60], [0.95, 0.50, 0.35], [0.10, 0.25, 0.45], [0.90, 0.85, 0.75]])


def poster(rng, w=768, h=1024):
    img = np.ones((h, w, 3)) * PALETTE[rng.integers(len(PALETTE))] * 0.35 + 0.6
    for _ in range(int(rng.integers(6, 12))):
        col = PALETTE[rng.integers(len(PALETTE))]
        if rng.random() < 0.5:
            cy, cx, r = rng.integers(0, h * 2 // 3), rng.integers(0, w), rng.integers(40, 200)
            yy, xx = np.ogrid[:h, :w]
            img[(yy - cy) ** 2 + (xx - cx) ** 2 < r * r] = col
        else:
            y0, x0 = rng.integers(0, h * 2 // 3), rng.integers(0, w)
            img[y0:y0 + rng.integers(20, 200), x0:x0 + rng.integers(20, 300)] = col
    stripes = (np.arange(w) // 6) % 2 == 0  # fine stripes, 6 px
    band = slice(h * 2 // 3, h * 2 // 3 + 40)
    img[band, stripes] = PALETTE[rng.integers(len(PALETTE))]
    img[h * 2 // 3 + 60:h * 2 // 3 + 110, 40:w - 40] = 0.08  # title
    _text_block(img, rng, 40, h * 2 // 3 + 130, w - 40, h - 30, 0.12)
    img[:12], img[-12:], img[:, :12], img[:, -12:] = 0.05, 0.05, 0.05, 0.05  # frame
    return img


def books(rng, w=1024, h=256):
    img = np.full((h, w, 3), 0.12)
    x = 0
    while x < w:
        bw = int(rng.integers(14, 42))
        bh = int(rng.integers(int(h * 0.7), h))
        col = PALETTE[rng.integers(len(PALETTE))] * rng.uniform(0.6, 1.0)
        img[h - bh:, x:x + bw - 2] = col
        for _ in range(int(rng.integers(1, 3))):  # bands and title bars
            yb = int(rng.integers(h - bh + 8, h - 20))
            img[yb:yb + 4, x + 2:x + bw - 4] = 0.9 if rng.random() < 0.5 else 0.05
        img[h - bh // 2:h - bh // 2 + int(bh * 0.3), x + bw // 2 - 2:x + bw // 2 + 1] = 0.95
        x += bw
    return img


def wood(rng, w=1024, h=1024, planks=6):
    n = _smooth_noise(rng, h, w, 64)
    y = np.arange(h)[:, None]
    grain = 0.5 + 0.5 * np.sin(y / 3.0 + 8 * n)
    base = np.array([0.55, 0.36, 0.20])
    img = base * (0.75 + 0.25 * grain[..., None]) * (0.85 + 0.3 * _smooth_noise(rng, h, w, 200)[..., None])
    pw = h // planks
    for k in range(planks):
        img[k * pw:k * pw + 3] = 0.12  # seams between planks
        off = int(rng.integers(0, w))
        img[k * pw:(k + 1) * pw, off:off + 3] = 0.12
        img[k * pw:(k + 1) * pw] *= rng.uniform(0.85, 1.1)
    return np.clip(img, 0, 1)


def rug(rng, w=1024, h=768):
    yy, xx = np.mgrid[:h, :w]
    d = (np.abs((xx % 96) - 48) + np.abs((yy % 96) - 48)) < 30
    img = np.where(d[..., None], [0.70, 0.18, 0.15], [0.92, 0.85, 0.70])
    img[(np.abs((xx % 96) - 48) + np.abs((yy % 96) - 48)) < 10] = [0.10, 0.25, 0.45]
    b = 60
    border = (xx < b) | (xx > w - b) | (yy < b) | (yy > h - b)
    img[border] = [0.10, 0.25, 0.45]
    img[border & (((xx + yy) // 12) % 2 == 0)] = [0.95, 0.70, 0.15]
    return img


def whiteboard(rng, w=1024, h=640):
    img = np.full((h, w, 3), 0.95)
    for _ in range(14):
        col = PALETTE[rng.integers(4)] * 0.8
        x, y = rng.uniform(80, w - 80), rng.uniform(80, h - 80)
        a = rng.uniform(0, 2 * math.pi)
        for _ in range(60):
            a += rng.normal(0, 0.35)
            x, y = np.clip(x + 6 * math.cos(a), 10, w - 10), np.clip(y + 6 * math.sin(a), 10, h - 10)
            img[int(y) - 2:int(y) + 2, int(x) - 2:int(x) + 2] = col
    _text_block(img, rng, 60, 40, w // 2, 160, [0.1, 0.2, 0.6], line_h=14, gap=10)
    img[:14], img[-14:], img[:, :14], img[:, -14:] = 0.6, 0.6, 0.6, 0.6
    return img


def calendar(rng, w=512, h=640):
    img = np.full((h, w, 3), 0.97)
    img[:220] = PALETTE[2] * 0.9  # photo area
    img[40:200, 40:w - 40] = (PALETTE[3] * 0.8) * (0.7 + 0.3 * _smooth_noise(rng, 160, w - 80, 20)[..., None])
    for r in range(5):
        for c in range(7):
            y, x = 250 + r * 76, 20 + c * 68
            img[y:y + 70, x:x + 64] = 0.9
            img[y + 6:y + 18, x + 6:x + 6 + int(rng.integers(10, 26))] = 0.1 if c < 6 else [0.8, 0.1, 0.1]
    return img


def window_view(rng, w=1024, h=768):
    y = np.linspace(0, 1, h)[:, None, None]
    img = (1 - y) * np.array([0.45, 0.65, 0.95]) + y * np.array([0.85, 0.9, 0.95])
    img = np.repeat(img, w, 1)
    for _ in range(9):  # buildings
        x0 = int(rng.integers(0, w - 60))
        bw, bh = int(rng.integers(60, 180)), int(rng.integers(150, 420))
        img[h - bh:, x0:x0 + bw] = rng.uniform(0.4, 0.8) * np.array([0.9, 0.85, 0.8])
        for wy in range(h - bh + 15, h - 10, 30):  # windows
            for wx in range(x0 + 10, x0 + bw - 15, 24):
                img[wy:wy + 14, wx:wx + 10] = [0.2, 0.3, 0.4]
    n = _smooth_noise(rng, h, w, 40)
    trees = (np.arange(h)[:, None] > h - 200 + 120 * n)
    img[trees] = np.array([0.15, 0.4, 0.15]) * (0.7 + 0.6 * n[trees])[:, None]
    return np.clip(img, 0, 1)


def fabric(rng, w=512, h=512, col=(0.25, 0.35, 0.50)):
    yy, xx = np.mgrid[:h, :w]
    weave = ((xx // 4 + yy // 4) % 2) * 0.12 + 0.88
    return np.array(col) * weave[..., None] * (0.85 + 0.3 * _smooth_noise(rng, h, w, 30)[..., None])


def cardboard(rng, w=512, h=512):
    img = np.array([0.62, 0.45, 0.28]) * (0.85 + 0.25 * _smooth_noise(rng, h, w, 25)[..., None])
    img[:, w // 2 - 30:w // 2 + 30] = [0.75, 0.62, 0.40]  # tape
    img[60:180, 60:220] = 0.95  # label
    _text_block(img, rng, 70, 70, 210, 170, 0.1, line_h=8, gap=6)
    img[300:330, 300:460] = 0.08  # printed arrow / logo
    return np.clip(img, 0, 1)


def plaster(rng, w=512, h=512, col=(0.86, 0.84, 0.78)):
    return np.array(col) * (0.93 + 0.1 * _smooth_noise(rng, h, w, 18)[..., None]
                            + 0.03 * rng.standard_normal((h, w, 1)))


# ---------------------------------------------------------------------- materials

def image_material(name, pixels, refl=0.5, rough=0.6, tile=None, emission=0.0):
    """Material from an RGB float image. ``tile``: metres per image repeat (Object coords);
    None stretches the image over the object (Generated coords). BOX projection either way."""
    h, w, _ = pixels.shape
    img = bpy.data.images.new(name, w, h, alpha=False)
    rgba = np.concatenate([np.clip(pixels[::-1], 0, 1), np.ones((h, w, 1))], 2).astype(np.float32)
    img.pixels.foreach_set(rgba.ravel())
    img.pack()
    mat = bpy.data.materials.new(name)
    mat["reflectivity"] = float(refl)
    nt = mat.node_tree
    if nt is None:
        mat.use_nodes = True
        nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF") or nt.nodes.new("ShaderNodeBsdfPrincipled")
    out = nt.nodes.get("Material Output") or nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    bsdf.inputs["Roughness"].default_value = rough
    tc = nt.nodes.new("ShaderNodeTexCoord")
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = img
    tex.projection = "BOX"
    tex.projection_blend = 0.0
    tex.interpolation = "Cubic"
    if tile is None:
        nt.links.new(tc.outputs["Generated"], tex.inputs["Vector"])
    else:
        mp = nt.nodes.new("ShaderNodeMapping")
        mp.inputs["Scale"].default_value = (1 / tile, 1 / tile, 1 / tile)
        nt.links.new(tc.outputs["Object"], mp.inputs["Vector"])
        nt.links.new(mp.outputs["Vector"], tex.inputs["Vector"])
    nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    if emission:
        nt.links.new(tex.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["Emission Strength"].default_value = emission
    mat.diffuse_color = (*pixels.reshape(-1, 3).mean(0), 1.0)
    return mat


def _with(obj, mat, dt_class="props"):
    obj["dt_class"] = dt_class
    obj.data.materials.clear()
    obj.data.materials.append(mat)
    return obj


def box(name, size, loc, mat, col, dt_class="props", yaw=0.0):
    b = C.box(name, size, loc, rot=(0.0, 0.0, yaw), col=col, dt_class=dt_class)
    return _with(b, mat, dt_class)


# --------------------------------------------------------------------------- room

def build_room(col, seed=11):
    rng = np.random.default_rng(seed)
    (x0, x1), (y0, y1), H = ROOM["x"], ROOM["y"], ROOM["h"]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    M = {
        "wall": image_material("Plaster", plaster(rng), 0.6, 0.8, tile=1.0),
        "wall_accent": image_material("PlasterAccent", plaster(rng, col=(0.55, 0.68, 0.72)), 0.5, 0.8, tile=1.0),
        "ceiling": image_material("Ceiling", plaster(rng, col=(0.93, 0.93, 0.92)), 0.7, 0.9, tile=1.0),
        "floor": image_material("Floorboards", wood(rng), 0.45, 0.5, tile=1.1),
        "rug": image_material("Rug", rug(rng), 0.35, 0.95),
        "table": image_material("TableTop", wood(rng, planks=3), 0.45, 0.35, tile=0.9),
        "dark": image_material("DarkWood", wood(rng, planks=4) * 0.45, 0.3, 0.5, tile=0.8),
        "sofa": image_material("SofaFabric", fabric(rng), 0.3, 0.95, tile=0.35),
        "chair": image_material("ChairFabric", fabric(rng, col=(0.65, 0.30, 0.20)), 0.3, 0.95, tile=0.3),
        "white": image_material("WhiteLacquer", plaster(rng, col=(0.92, 0.92, 0.90)), 0.7, 0.3, tile=0.5),
        "metal": image_material("Metal", plaster(rng, col=(0.25, 0.26, 0.28)), 0.4, 0.3, tile=0.5),
        "box": image_material("Cardboard", cardboard(rng), 0.45, 0.9),
        "board": image_material("Whiteboard", whiteboard(rng), 0.7, 0.2),
        "calendar": image_material("Calendar", calendar(rng), 0.6, 0.6),
        "window": image_material("WindowView", window_view(rng), 0.1, 0.5, emission=1.2),
        "screen": image_material("Monitor", poster(rng, 960, 540) * 0.8, 0.1, 0.2, emission=0.6),
        "plant": image_material("Leaves", fabric(rng, col=(0.20, 0.45, 0.18)), 0.4, 0.8, tile=0.2),
    }

    # Shell: floor, ceiling, 4 walls (the west half of the north wall in an accent colour).
    box("Floor", (x1 - x0 + 2 * WALL_T, y1 - y0 + 2 * WALL_T, 0.1), (cx, cy, -0.05), M["floor"], col, "ground")
    box("Ceiling", (x1 - x0 + 2 * WALL_T, y1 - y0 + 2 * WALL_T, 0.1), (cx, cy, H + 0.05), M["ceiling"], col,
        "concrete_structure")
    box("WallS", (x1 - x0 + 2 * WALL_T, WALL_T, H), (cx, y0 - WALL_T / 2, H / 2), M["wall"], col, "masonry")
    box("WallN_E", ((x1 - x0) / 2 + WALL_T, WALL_T, H), (cx + (x1 - x0) / 4 + WALL_T / 2, y1 + WALL_T / 2, H / 2),
        M["wall"], col, "masonry")
    box("WallN_W", ((x1 - x0) / 2 + WALL_T, WALL_T, H), (cx - (x1 - x0) / 4 - WALL_T / 2, y1 + WALL_T / 2, H / 2),
        M["wall_accent"], col, "masonry")
    box("WallW", (WALL_T, y1 - y0, H), (x0 - WALL_T / 2, cy, H / 2), M["wall"], col, "masonry")
    box("WallE", (WALL_T, y1 - y0, H), (x1 + WALL_T / 2, cy, H / 2), M["wall"], col, "masonry")
    box("Skirting", (x1 - x0, 0.015, 0.08), (cx, y0 + 0.0075, 0.04), M["white"], col)

    # Rug, table and four chairs at the table ends / sides.
    box("Rug", (2.8, 2.0, 0.01), (3.5, 2.75, 0.005), M["rug"], col, "ground")
    box("TableTop", (1.6, 0.9, 0.04), (3.5, 2.75, 0.74), M["table"], col)
    for dx in (-0.72, 0.72):
        for dy in (-0.37, 0.37):
            box("TableLeg", (0.05, 0.05, 0.72), (3.5 + dx, 2.75 + dy, 0.36), M["dark"], col)
    for k, (x, y, yaw) in enumerate(((2.45, 2.75, 0.0), (4.55, 2.75, math.pi), (3.1, 2.05, math.pi / 2),
                                     (3.9, 3.45, -math.pi / 2))):
        box(f"ChairSeat{k}", (0.42, 0.42, 0.06), (x, y, 0.46), M["chair"], col, yaw=yaw)
        bx, by = x - 0.19 * math.cos(yaw), y - 0.19 * math.sin(yaw)
        box(f"ChairBack{k}", (0.04, 0.42, 0.45), (bx, by, 0.72), M["chair"], col, yaw=yaw)
        for dx in (-0.18, 0.18):
            for dy in (-0.18, 0.18):
                lx = x + dx * math.cos(yaw) - dy * math.sin(yaw)
                ly = y + dx * math.sin(yaw) + dy * math.cos(yaw)
                box(f"ChairLeg{k}", (0.03, 0.03, 0.43), (lx, ly, 0.215), M["metal"], col)

    # Sofa along the south wall, under a pair of posters.
    box("SofaSeat", (2.0, 0.85, 0.42), (1.8, 0.45, 0.21), M["sofa"], col)
    box("SofaBack", (2.0, 0.2, 0.45), (1.8, 0.12, 0.65), M["sofa"], col)
    for s in (-1, 1):
        box("SofaArm", (0.18, 0.85, 0.22), (1.8 + s * 0.91, 0.45, 0.53), M["sofa"], col)
    box("Cushion", (0.45, 0.12, 0.35), (1.2, 0.3, 0.58), M["chair"], col)
    for k, x in enumerate((1.25, 2.35)):
        box(f"PosterS{k}", (0.6, 0.02, 0.8), (x, y0 + 0.01, 1.55), image_material(f"PosterS{k}", poster(rng)),
            col)

    # Window (emissive view) on the south wall, east half; plant in the south-east corner.
    box("WindowFrame", (1.6, 0.04, 1.3), (5.2, y0 + 0.02, 1.5), M["white"], col)
    box("WindowView", (1.5, 0.05, 1.2), (5.2, y0 + 0.03, 1.5), M["window"], col)
    box("WindowSill", (1.7, 0.18, 0.04), (5.2, y0 + 0.09, 0.86), M["white"], col)
    box("PlantPot", (0.35, 0.35, 0.4), (6.55, 0.5, 0.2), M["white"], col)
    for k in range(7):
        a = 2 * math.pi * k / 7
        box(f"Leaf{k}", (0.08, 0.45, 0.03), (6.55 + 0.15 * math.cos(a), 0.5 + 0.15 * math.sin(a),
                                              0.6 + 0.06 * k), M["plant"], col, yaw=a)

    # Desk with monitor, keyboard and boxes along the east wall; calendar above it.
    box("DeskTop", (0.7, 1.5, 0.04), (6.62, 1.85, 0.74), M["white"], col)
    for dy in (-0.7, 0.7):
        box("DeskSide", (0.65, 0.04, 0.72), (6.62, 1.85 + dy, 0.36), M["white"], col)
    box("Monitor", (0.03, 0.62, 0.36), (6.8, 1.85, 1.1), M["screen"], col)
    box("MonitorBack", (0.04, 0.64, 0.38), (6.83, 1.85, 1.1), M["metal"], col)
    box("MonitorStand", (0.12, 0.06, 0.2), (6.82, 1.85, 0.85), M["metal"], col)
    box("Keyboard", (0.16, 0.45, 0.02), (6.45, 1.85, 0.77), M["metal"], col)
    box("Calendar", (0.02, 0.45, 0.56), (x1 - 0.01, 1.0, 1.6), M["calendar"], col)
    box("PosterE", (0.02, 0.6, 0.8), (x1 - 0.01, 3.6, 1.5), image_material("PosterE", poster(rng)), col)
    for k, (x, y, z, s) in enumerate(((6.5, 4.6, 0.25, 0.5), (6.45, 4.62, 0.65, 0.4), (6.0, 4.85, 0.2, 0.4))):
        box(f"Box{k}", (s, s, s), (x, y, z), M["box"], col, yaw=0.2 * k)

    # Bookshelf (east half of the north wall) and whiteboard (west half).
    bx0, bx1, depth, bh = 3.7, 5.5, 0.33, 2.0
    by = y1 - depth / 2
    box("ShelfBack", (bx1 - bx0, 0.02, bh), ((bx0 + bx1) / 2, y1 - 0.01, bh / 2), M["dark"], col)
    for s in (bx0, bx1):
        box("ShelfSide", (0.03, depth, bh), (s, by, bh / 2), M["dark"], col)
    rows = 5
    for r in range(rows + 1):
        z = 0.05 + r * (bh - 0.1) / rows
        box("ShelfBoard", (bx1 - bx0, depth, 0.025), ((bx0 + bx1) / 2, by, z), M["dark"], col)
        if r < rows:
            box(f"Books{r}", (bx1 - bx0 - 0.06, 0.24, 0.3), ((bx0 + bx1) / 2, y1 - 0.15, z + 0.165),
                image_material(f"Books{r}", books(rng)), col)
    box("Whiteboard", (2.0, 0.02, 1.2), (1.8, y1 - 0.01, 1.5), M["board"], col)
    box("BoardTray", (2.0, 0.08, 0.03), (1.8, y1 - 0.04, 0.88), M["metal"], col)

    # Cabinet with a lamp and a small poster on the west wall.
    box("Cabinet", (0.45, 1.4, 0.9), (0.24, 4.2, 0.45), M["white"], col)
    for k in range(3):
        box(f"Drawer{k}", (0.01, 1.3, 0.02), (0.47, 4.2, 0.2 + 0.28 * k), M["metal"], col)
    box("Lamp", (0.18, 0.18, 0.4), (0.24, 4.6, 1.1), M["chair"], col)
    box("PosterW", (0.02, 0.9, 0.65), (x0 + 0.01, 2.4, 1.6), image_material("PosterW", poster(rng, 1024, 768)),
        col)
    box("DoorW", (0.04, 0.9, 2.05), (x0 + 0.02, 1.0, 1.025), M["dark"], col)
    box("DoorHandle", (0.05, 0.12, 0.03), (x0 + 0.06, 1.35, 1.0), M["metal"], col)


def setup_lights(scene):
    world = bpy.data.worlds.new("RoomWorld")
    scene.world = world
    nt = world.node_tree
    if nt is None:
        world.use_nodes = True
        nt = world.node_tree
    nt.nodes.clear()
    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs["Color"].default_value = (0.8, 0.82, 0.85, 1.0)
    bg.inputs["Strength"].default_value = 0.35
    out = nt.nodes.new("ShaderNodeOutputWorld")
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])
    (x0, x1), (y0, y1), H = ROOM["x"], ROOM["y"], ROOM["h"]
    for k, (x, y) in enumerate(((2.0, 2.75), (5.0, 2.75))):
        d = bpy.data.lights.new(f"Ceiling{k}", "AREA")
        d.energy = 450.0
        d.size = 1.2
        d.color = (1.0, 0.95, 0.88)
        o = bpy.data.objects.new(f"Ceiling{k}", d)
        scene.collection.objects.link(o)
        o.location = (x, y, H - 0.02)
    sun = bpy.data.lights.new("WindowLight", "AREA")  # daylight through the window
    sun.energy = 250.0
    sun.size = 1.5
    sun.color = (0.9, 0.95, 1.0)
    o = bpy.data.objects.new("WindowLight", sun)
    scene.collection.objects.link(o)
    o.location = (5.2, y0 + 0.3, 1.6)
    o.rotation_euler = (math.radians(90), 0, 0)  # light faces +y, into the room
