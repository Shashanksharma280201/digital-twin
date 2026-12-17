"""Two-storey house under construction (gen_world.py --variant house).

A 10 x 8 m RCC-frame house with brick walls, at mixed stages, inside a fenced plot:

  ground floor (finishing stage)  walls up and plastered (hall: grey cement plaster, living room:
      primed white, kitchen: still bare brick), concrete lintels, screed floor, a concrete kitchen
      counter, conduits and switch boxes, hanging work bulbs, materials and tools lying around;
  first floor (structure stage)   bare slab, columns with starter bars (two still in formwork),
      half-built brick walls, edge-protection rails, rebar, bricks, sand, cement bags, timber;
  stairs                          a solid concrete flight along the west wall with a temporary rail;
  outside                         scaffold on the south and east faces, sand and aggregate piles,
      a concrete mixer, a skip, stacked bricks and a corrugated-iron site fence.

Every surface uses a real photo-scanned PBR material (Poly Haven, CC0: colour, normal, roughness),
scaled to its true size, from $DT_DATA/assets/pbr (sim/blender/fetch_assets.py --pbr). Without them
it falls back to the procedural materials of common.py. Normal maps only change the shading; the
geometry the LiDAR sees is exactly the mesh, so the ground truth stays 1:1.

World frame: metres, ground-floor finished level z = 0, outside ground z = -0.15, first floor
z = 3.0. HOUSE_TOUR (used by walk.py) visits every room on both floors via the stairs.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import bpy
import numpy as np

import common as C

PBR = Path(os.environ.get("DT_DATA", Path.home() / "dt_data")) / "assets" / "pbr"

W, D = 10.0, 8.0          # footprint x, y
T = 0.23                  # 9" brick exterior walls
TP = 0.115                # 4.5" partitions
H1 = 3.0                  # first-floor level
SLAB = 0.15
BEAM = 0.30               # perimeter beam depth (below the slab)
WALL_TOP = H1 - SLAB - BEAM   # 2.55, brick stops under the beam
GROUND = -0.15
PL = 0.012                # plaster thickness
STAIR = {"x0": T, "x1": T + 1.0, "y0": 1.0, "risers": 17, "going": 0.26}
STAIR["rise"] = H1 / STAIR["risers"]
STAIR["y1"] = STAIR["y0"] + (STAIR["risers"] - 1) * STAIR["going"]   # top tread meets the slab
OPENING = (T, T + 1.05, 0.55, STAIR["y1"])                            # stairwell in the first slab
# Column footprints (x0, x1, y0, y1): corners, middle of the long walls, middle of the short walls.
COLS = [(0.0, 0.3, 0.0, T), (4.85, 5.15, 0.0, T), (W - 0.3, W, 0.0, T),
        (0.0, 0.3, D - T, D), (4.85, 5.15, D - T, D), (W - 0.3, W, D - T, D),
        (0.0, T, 3.85, 4.15), (W - T, W, 3.85, 4.15)]

# Operator route, base_link xy. ("spin", s) after a point = turn 360 deg on the spot for s seconds.
# Ground floor: hall -> living room -> kitchen -> hall -> up the stairs -> first floor loop ->
# down the stairs -> back to the start (loop closure).
HOUSE_TOUR = [
    (2.6, 1.3), ("spin", 16.0),
    (2.7, 2.65), (3.4, 2.65), (4.7, 2.65),                       # door hall -> living
    (5.2, 1.3), (6.8, 1.3), ("spin", 16.0), (9.0, 1.3), (9.0, 4.1), (7.2, 4.1), (5.6, 4.0),
    (5.6, 4.6), (5.6, 5.4), (5.7, 6.3), (7.4, 6.3), ("spin", 16.0), (9.1, 6.3),   # into the kitchen
    (8.2, 5.8), (5.6, 6.45), (4.6, 6.45), (3.4, 6.45),           # door kitchen -> hall
    (2.6, 6.6), ("spin", 14.0), (2.6, 4.0), (2.4, 0.8), (1.5, 0.66), (0.73, 0.66),
    (0.73, 1.1), (0.73, 3.0), (0.73, 5.0), (0.73, 5.9),          # up the stairs
    (1.4, 6.9), (3.0, 7.0), ("spin", 16.0), (6.0, 7.0), (8.9, 6.9), (8.9, 4.0), ("spin", 16.0),
    (8.9, 1.2), (6.0, 1.2), (3.0, 1.3), ("spin", 16.0), (2.2, 3.5), (2.0, 5.7), (1.3, 6.2),
    (0.73, 5.9), (0.73, 5.0), (0.73, 3.0), (0.73, 1.1),          # down the stairs
    (0.73, 0.66), (1.5, 0.66), (2.4, 0.9), (2.6, 1.3),
]
STAIR_ZONE = (STAIR["x0"] - 0.05, STAIR["x1"] + 0.1, STAIR["y0"] - 0.35, STAIR["y1"] + 0.6)

# Site state for revisit tests: DT_HOUSE_STATE=day2 builds the same site a few days later (see
# DAY2_CHANGES), day3 a few days after that (day-2 changes kept, plus DAY3_CHANGES). Everything else,
# random shapes included, is identical to day 1.
STATE = os.environ.get("DT_HOUSE_STATE", "day1")
DAY2_CHANGES = [
    {"kind": "removed", "what": "OSB sheet stack used up (ground floor, living room)", "box": (6.25, 7.55, 2.05, 3.35, 0.0, 0.2)},
    {"kind": "moved", "what": "paint buckets moved across the living room", "box": (8.0, 8.55, 2.25, 2.95, 0.0, 0.33),
     "to": (6.45, 7.1, 2.35, 3.1, 0.0, 0.33)},
    {"kind": "removed", "what": "brick stack and its pallet used up (first floor)", "box": (6.9, 8.1, 2.1, 3.1, 3.0, 3.85)},
    {"kind": "added", "what": "new stack of cement bags (first floor)", "box": (7.85, 8.51, 3.3, 3.96, 3.0, 3.39)},
    {"kind": "moved", "what": "skip moved to the south-west corner (outside)", "box": (-5.5, -3.0, 6.5, 8.2, -0.15, 1.05),
     "to": (-5.5, -3.0, -1.5, 0.2, -0.15, 1.05)},
]

DAY3_CHANGES = [  # relative to day 2
    {"kind": "removed", "what": "floor tile boxes laid (ground floor, kitchen)", "box": (4.35, 5.15, 7.15, 7.75, 0.0, 0.25)},
    {"kind": "removed", "what": "mixing tub taken away (ground floor, living room)", "box": (7.7, 8.5, 3.2, 3.8, 0.0, 0.25)},
    {"kind": "added", "what": "block stack grown by a new delivery (yard)", "box": (12.0, 13.2, 10.0, 11.0, 0.85, 1.65)},
    {"kind": "removed", "what": "one brick stack used up (yard)", "box": (14.1, 15.2, -3.6, -2.6, -0.15, 0.75)},
]
CHANGES = {"day2": DAY2_CHANGES, "day3": DAY3_CHANGES}

_TILE_OVERRIDE = {"brick_4": 1.25}   # Poly Haven lists 0.5 m; its 16 courses need ~1.25 m (78 mm/course)


# ------------------------------------------------------------------ materials

def pbr(name, tex, refl, tint=(1.0, 1.0, 1.0), tile=None, normal=0.7, rough=1.0, fallback="concrete"):
    """Principled material from a Poly Haven PBR set, box-projected at the texture's true size."""
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    d = PBR / tex
    if not (d / "diff_2k.jpg").exists():
        m = C.material(fallback).copy()
        m.name = name
        m["reflectivity"] = float(refl)
        return m
    info = json.loads((d / "info.json").read_text())
    size = tile or _TILE_OVERRIDE.get(tex) or (info["dimensions_mm"][0] / 1000.0)
    mat = bpy.data.materials.new(name)
    mat["reflectivity"] = float(refl)
    nt = mat.node_tree
    if nt is None:
        mat.use_nodes = True
        nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF") or nt.nodes.new("ShaderNodeBsdfPrincipled")
    out = nt.nodes.get("Material Output") or nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    tc = nt.nodes.new("ShaderNodeTexCoord")
    mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Scale"].default_value = (1 / size, 1 / size, 1 / size)
    nt.links.new(tc.outputs["Object"], mp.inputs["Vector"])

    def image(kind, colour):
        node = nt.nodes.new("ShaderNodeTexImage")
        node.image = bpy.data.images.load(str(d / f"{kind}_2k.jpg"), check_existing=True)
        if not colour:
            node.image.colorspace_settings.name = "Non-Color"
        node.projection = "BOX"
        node.projection_blend = 0.25
        nt.links.new(mp.outputs["Vector"], node.inputs["Vector"])
        return node

    col = image("diff", True)
    if tint != (1.0, 1.0, 1.0):
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        mix.blend_type = "MULTIPLY"
        mix.inputs["Factor"].default_value = 1.0
        nt.links.new(col.outputs["Color"], mix.inputs["A"])
        mix.inputs["B"].default_value = (*tint, 1.0)
        nt.links.new(mix.outputs["Result"], bsdf.inputs["Base Color"])
    else:
        nt.links.new(col.outputs["Color"], bsdf.inputs["Base Color"])
    r = image("rough", False)
    if rough != 1.0:
        mul = nt.nodes.new("ShaderNodeMath")
        mul.operation = "MULTIPLY"
        mul.inputs[1].default_value = rough
        nt.links.new(r.outputs["Color"], mul.inputs[0])
        nt.links.new(mul.outputs["Value"], bsdf.inputs["Roughness"])
    else:
        nt.links.new(r.outputs["Color"], bsdf.inputs["Roughness"])
    n = image("nor_gl", False)
    nm = nt.nodes.new("ShaderNodeNormalMap")
    nm.inputs["Strength"].default_value = normal
    nt.links.new(n.outputs["Color"], nm.inputs["Color"])
    nt.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
    mat.diffuse_color = (0.5, 0.5, 0.5, 1.0)
    return mat


def flat(name, rgb, refl, rough=0.6, metal=0.0, emit=0.0):
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    mat = bpy.data.materials.new(name)
    mat["reflectivity"] = float(refl)
    nt = mat.node_tree
    if nt is None:
        mat.use_nodes = True
        nt = mat.node_tree
    b = nt.nodes.get("Principled BSDF") or nt.nodes.new("ShaderNodeBsdfPrincipled")
    b.inputs["Base Color"].default_value = (*rgb, 1.0)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    if emit:
        b.inputs["Emission Color"].default_value = (*rgb, 1.0)
        b.inputs["Emission Strength"].default_value = emit
    mat.diffuse_color = (*rgb, 1.0)
    return mat


def materials():
    return {
        "column": pbr("RCC_Column", "concrete_layers_02", 0.45),
        "slab": pbr("RCC_Slab", "brushed_concrete", 0.45),
        "screed": pbr("Screed", "concrete_floor_worn_001", 0.40, tint=(1.15, 1.12, 1.08)),
        "rough_floor": pbr("RoughScreed", "concrete_floor_02", 0.40),
        "brick": pbr("Brick", "brick_4", 0.35, fallback="blocks"),
        "cement_plaster": pbr("CementPlaster", "grey_plaster_02", 0.50),
        "primer": pbr("PrimedPlaster", "plastered_wall", 0.65, tint=(1.05, 1.05, 1.03)),
        "lintel": pbr("Lintel", "chipped_concrete", 0.45),
        "planks": pbr("Planks", "raw_plank_wall", 0.45, fallback="plywood"),
        "osb": pbr("OSB", "oriented_strand_board", 0.50, fallback="plywood"),
        "plywood": pbr("Plywood", "plywood", 0.50, fallback="plywood"),
        "rebar": pbr("Rebar", "rusty_metal_02", 0.25, tint=(0.75, 0.55, 0.45), tile=0.4, fallback="rebar"),
        "corrugated": pbr("Corrugated", "rusty_corrugated_iron", 0.35, fallback="steel"),
        "checker": pbr("CheckerPlate", "metal_plate", 0.40, fallback="steel"),
        "mud": pbr("Mud", "brown_mud_dry", 0.25, fallback="soil"),
        "sand": pbr("Sand", "sandy_gravel", 0.35, tint=(1.15, 1.05, 0.85), fallback="gravel"),
        "aggregate": pbr("Aggregate", "gravel_floor", 0.30, fallback="gravel"),
        "laterite": pbr("Laterite", "red_laterite_soil_stones", 0.25, fallback="soil"),
        "blocks": pbr("Blocks", "concrete_block_wall", 0.40, fallback="blocks"),
        "steel": C.material("steel"),
        "galv": C.material("galvanised"),
        "orange": C.material("safety_orange"),
        "yellow": C.material("safety_yellow"),
        "bag": flat("CementBag", (0.80, 0.78, 0.70), 0.60, rough=0.85),
        "bag_print": flat("CementBagPrint", (0.75, 0.15, 0.10), 0.45, rough=0.8),
        "pvc": flat("PVC", (0.55, 0.57, 0.58), 0.55, rough=0.45),
        "conduit": flat("Conduit", (0.90, 0.90, 0.88), 0.65, rough=0.5),
        "switchbox": flat("SwitchBox", (0.12, 0.12, 0.13), 0.20, rough=0.6),
        "bucket": flat("Bucket", (0.92, 0.92, 0.90), 0.65, rough=0.4),
        "tub": flat("MortarTub", (0.05, 0.05, 0.05), 0.10, rough=0.7),
        "blue": flat("WaterDrum", (0.08, 0.25, 0.60), 0.35, rough=0.5),
        "cable": flat("Cable", (0.03, 0.03, 0.03), 0.10, rough=0.6),
        "bulb": flat("Bulb", (1.0, 0.85, 0.6), 0.70, rough=0.3, emit=40.0),
        "cardboard": flat("TileBox", (0.62, 0.48, 0.30), 0.45, rough=0.9),
        "tarp": C.material("tarp_green"),
    }


# ------------------------------------------------------------------- geometry

def box(name, x0, x1, y0, y1, z0, z1, mat, col, cls):
    b = C.box(name, (x1 - x0, y1 - y0, z1 - z0), ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
              col=col, dt_class=cls)
    b.data.materials.clear()
    b.data.materials.append(mat)
    return b


def wall(name, axis, band, span, z0, z1, mat, col, openings=(), plaster=None, lintel=None, cls="masonry"):
    """Straight wall along ``axis`` ('x' or 'y') over ``span`` (a0, a1), thickness ``band`` (b0, b1)
    across it, from z0 to z1. ``openings``: (a0, a1, sill, head), heights above z0.
    ``plaster``: {side: material_fn(a_mid) -> material or None}, side '-' (low b) or '+' (high b).
    ``lintel``: material for a concrete lintel above each opening that does not reach z1."""
    a0, a1 = span
    b0, b1 = band
    pieces = []  # (a0, a1, z0, z1, material, cls)
    cuts = sorted(openings)
    a = a0
    for o0, o1, sill, head in cuts:
        if o0 > a:
            pieces.append((a, o0, z0, z1, mat, cls))
        if sill > 0:
            pieces.append((o0, o1, z0, z0 + sill, mat, cls))
        if z0 + head < z1 - 1e-3:
            top = z0 + head
            if lintel is not None:
                pieces.append((o0, o1, top, min(top + 0.15, z1), lintel, "concrete_structure"))
                top += 0.15
            if top < z1 - 1e-3:
                pieces.append((o0, o1, top, z1, mat, cls))
        a = o1
    if a < a1:
        pieces.append((a, a1, z0, z1, mat, cls))

    def make(nm, p0, p1, q0, q1, za, zb, m, c):
        if axis == "x":
            return box(nm, p0, p1, q0, q1, za, zb, m, col, c)
        return box(nm, q0, q1, p0, p1, za, zb, m, col, c)

    objs = [make(name, p0, p1, b0, b1, za, zb, m, c) for p0, p1, za, zb, m, c in pieces]
    for side, fn in (plaster or {}).items():
        for p0, p1, za, zb, _, _ in pieces:
            m = fn((p0 + p1) / 2)
            if m is None:
                continue
            q0, q1 = (b0 - PL, b0) if side == "-" else (b1, b1 + PL)
            objs.append(make(f"{name}_plaster", p0, p1, q0, q1, za, zb, m, "masonry"))
    return objs


def split_at_columns(span, axis, band):
    """Wall spans between the columns that sit in this wall line."""
    a0, a1 = span
    cuts = []
    for x0, x1, y0, y1 in COLS:
        c0, c1, d0, d1 = (x0, x1, y0, y1) if axis == "x" else (y0, y1, x0, x1)
        if d0 < band[1] - 1e-6 and d1 > band[0] + 1e-6 and c1 > a0 and c0 < a1:
            cuts.append((max(c0, a0), min(c1, a1)))
    out, a = [], a0
    for c0, c1 in sorted(cuts):
        if c0 > a + 1e-6:
            out.append((a, c0))
        a = max(a, c1)
    if a < a1 - 1e-6:
        out.append((a, a1))
    return out


def openings_in(openings, s0, s1):
    return [o for o in openings if o[0] >= s0 - 1e-6 and o[1] <= s1 + 1e-6]


def mound(name, radius, height, loc, mat, col, rng, res=28):
    """Heap of loose material: a noisy cone."""
    verts, faces = [], []
    rings = 8
    for i in range(rings + 1):
        r = radius * (1 - i / rings)
        z = height * (1 - (1 - i / rings) ** 1.6)
        for j in range(res):
            a = 2 * math.pi * j / res
            k = 1 + (0.12 * rng.standard_normal() if 0 < i < rings else 0)
            verts.append((loc[0] + r * k * math.cos(a), loc[1] + r * k * math.sin(a), loc[2] + z))
    for i in range(rings):
        for j in range(res):
            a, b = i * res + j, i * res + (j + 1) % res
            faces.append((a, b, b + res, a + res))
    obj = C.mesh_object(name, verts, faces, col)
    obj["dt_class"] = "props"
    obj.data.materials.append(mat)
    for p in obj.data.polygons:
        p.use_smooth = True
    return obj


def tube(name, p0, p1, r, mat, col, cls="scaffold", verts=8):
    o = C.tube_between(name, p0, p1, r, verts=verts, col=col, dt_class=cls)
    o.data.materials.clear()
    o.data.materials.append(mat)
    return o


# -------------------------------------------------------------------- the house

def structure(M, col):
    o = []
    # Ground-floor slab / plinth (finished level 0, 0.15 above the outside ground).
    o.append(box("PlinthSlab", 0, W, 0, D, GROUND - 0.15, 0.0, M["screed"], col, "concrete_structure"))
    o.append(box("KitchenScreed", 4.06, W - T, 5.06, D - T, 0.0, 0.008, M["rough_floor"], col,
                 "concrete_structure"))
    # First-floor slab around the stairwell opening.
    ox0, ox1, oy0, oy1 = OPENING
    z0, z1 = H1 - SLAB, H1
    for nm, x0, x1, y0, y1 in (("SlabN", 0, W, oy1, D), ("SlabE", ox1, W, 0, oy1),
                               ("SlabW", 0, ox0, 0, oy1), ("SlabS", ox0, ox1, 0, oy0)):
        o.append(box(nm, x0, x1, y0, y1, z0, z1, M["slab"], col, "concrete_structure"))
    # Perimeter beams on top of the ground-floor walls, and one beam across the living room.
    zb0, zb1 = WALL_TOP, H1 - SLAB
    o.append(box("BeamS", 0, W, 0, T, zb0, zb1, M["column"], col, "concrete_structure"))
    o.append(box("BeamN", 0, W, D - T, D, zb0, zb1, M["column"], col, "concrete_structure"))
    o.append(box("BeamW", 0, T, T, D - T, zb0, zb1, M["column"], col, "concrete_structure"))
    o.append(box("BeamE", W - T, W, T, D - T, zb0, zb1, M["column"], col, "concrete_structure"))
    o.append(box("BeamLiving", 6.9, 7.13, T, 4.9425, zb0, zb1, M["column"], col, "concrete_structure"))
    # Ground-floor columns (in the wall lines, up to the beams).
    for k, (x0, x1, y0, y1) in enumerate(COLS):
        o.append(box(f"ColG{k}", x0, x1, y0, y1, 0.0, WALL_TOP, M["column"], col, "concrete_structure"))
    # Stairs: solid concrete steps along the west wall, 17 risers to the first floor.
    s = STAIR
    for k in range(s["risers"] - 1):
        ya = s["y0"] + k * s["going"]
        o.append(box(f"Step{k}", s["x0"], s["x1"], ya, ya + s["going"], 0.0, (k + 1) * s["rise"],
                     M["slab"], col, "concrete_structure"))
    return o


def ground_floor_walls(M, col):
    o = []
    hall = lambda a: M["cement_plaster"]          # noqa: E731
    # Interior finish of the exterior walls by room (x along south/north walls, y along east/west).
    def sn_inside(a):  # south / north walls: hall (x < 4) cement plaster, east part by room
        return M["cement_plaster"] if a < 4.0 else None
    south_open = [(2.0, 3.0, 0.0, 2.1), (5.6, 7.6, 0.9, 2.1), (8.2, 9.4, 0.9, 2.1)]
    north_open = [(2.0, 3.0, 1.0, 2.1), (6.0, 8.0, 1.0, 2.1)]
    west_open = [(6.2, 7.4, 0.9, 2.1)]
    east_open = [(1.5, 3.5, 0.9, 2.1), (6.0, 7.2, 1.0, 2.1)]
    south_plaster = lambda a: M["cement_plaster"] if a < 4.0 else M["primer"]   # noqa: E731
    north_plaster = sn_inside                                                  # kitchen: bare brick
    for s0, s1 in split_at_columns((0, W), "x", (0, T)):
        o += wall("WallS", "x", (0, T), (s0, s1), 0.0, WALL_TOP, M["brick"], col,
                  openings_in(south_open, s0, s1), {"+": south_plaster}, M["lintel"])
    for s0, s1 in split_at_columns((0, W), "x", (D - T, D)):
        o += wall("WallN", "x", (D - T, D), (s0, s1), 0.0, WALL_TOP, M["brick"], col,
                  openings_in(north_open, s0, s1), {"-": north_plaster}, M["lintel"])
    for s0, s1 in split_at_columns((T, D - T), "y", (0, T)):
        o += wall("WallW", "y", (0, T), (s0, s1), 0.0, WALL_TOP, M["brick"], col,
                  openings_in(west_open, s0, s1), {"+": hall}, M["lintel"])
    east_plaster = lambda a: M["primer"] if a < 5.0 else None   # noqa: E731
    for s0, s1 in split_at_columns((T, D - T), "y", (W - T, W)):
        o += wall("WallE", "y", (W - T, W), (s0, s1), 0.0, WALL_TOP, M["brick"], col,
                  openings_in(east_open, s0, s1), {"-": east_plaster}, M["lintel"])
    # Columns get the same finish as the wall they sit in (thin layers on the room side).
    for k, (x0, x1, y0, y1) in enumerate(COLS):
        cx = (x0 + x1) / 2
        cy = (y0 + y1) / 2
        if y1 <= T + 1e-6:
            m = south_plaster(cx)
            o.append(box(f"ColGPl{k}", x0, x1, T, T + PL, 0.0, WALL_TOP, m, col, "masonry"))
        elif y0 >= D - T - 1e-6:
            m = north_plaster(cx)
            if m is not None:
                o.append(box(f"ColGPl{k}", x0, x1, D - T - PL, D - T, 0.0, WALL_TOP, m, col, "masonry"))
        elif x1 <= T + 1e-6:
            o.append(box(f"ColGPl{k}", T, T + PL, y0, y1, 0.0, WALL_TOP, hall(cy), col, "masonry"))
        else:
            m = east_plaster(cy)
            if m is not None:
                o.append(box(f"ColGPl{k}", W - T - PL, W - T, y0, y1, 0.0, WALL_TOP, m, col, "masonry"))
    # Plaster on the room side of the perimeter beams (between columns, matching the walls below).
    o.append(box("BeamSPl", 0.3, W - 0.3, T, T + PL, WALL_TOP, H1 - SLAB, M["primer"], col, "masonry"))
    o.append(box("BeamWPl", T, T + PL, T + PL, D - T, WALL_TOP, H1 - SLAB, M["cement_plaster"], col, "masonry"))
    # Partitions (half-brick, to the slab): x = 4 (hall | living, kitchen) and y = 5 (living | kitchen).
    px = (4.0 - TP / 2, 4.0 + TP / 2)
    o += wall("PartHallLiving", "y", px, (T, 5.0 - TP / 2), 0.0, H1 - SLAB, M["brick"], col,
              [(2.2, 3.1, 0.0, 2.1)], {"-": hall, "+": lambda a: M["primer"]}, M["lintel"])
    o += wall("PartHallKitchen", "y", px, (5.0 - TP / 2, D - T), 0.0, H1 - SLAB, M["brick"], col,
              [(6.0, 6.9, 0.0, 2.1)], {"-": hall}, M["lintel"])
    py = (5.0 - TP / 2, 5.0 + TP / 2)
    o += wall("PartLivingKitchen", "x", py, (px[1], W - T), 0.0, H1 - SLAB, M["brick"], col,
              [(5.0, 6.2, 0.0, 2.1)], {"-": lambda a: M["primer"]}, M["lintel"])
    # Living-room ceiling: primed (a thin layer under the slab), the rest stays bare concrete.
    o.append(box("LivingCeiling", px[1] + PL, W - T - PL, T + PL, py[0] - PL, H1 - SLAB - 0.006, H1 - SLAB,
                 M["primer"], col, "masonry"))
    # Window frames (timber, mid-wall) in the living room; the others are still rough openings.
    for (a0, a1, sill, head) in [(5.6, 7.6, 0.9, 2.1), (8.2, 9.4, 0.9, 2.1)]:
        fy0, fy1 = 0.08, 0.15
        o.append(box("FrameB", a0, a1, fy0, fy1, sill, sill + 0.06, M["planks"], col, "props"))
        o.append(box("FrameT", a0, a1, fy0, fy1, head - 0.06, head, M["planks"], col, "props"))
        o.append(box("FrameL", a0, a0 + 0.06, fy0, fy1, sill + 0.06, head - 0.06, M["planks"], col, "props"))
        o.append(box("FrameR", a1 - 0.06, a1, fy0, fy1, sill + 0.06, head - 0.06, M["planks"], col, "props"))
        o.append(box("FrameM", (a0 + a1) / 2 - 0.03, (a0 + a1) / 2 + 0.03, fy0, fy1, sill + 0.06, head - 0.06,
                     M["planks"], col, "props"))
    # Door frame at the entrance.
    o.append(box("DoorFrameL", 2.0, 2.07, 0.05, 0.18, 0.0, 2.1, M["planks"], col, "props"))
    o.append(box("DoorFrameR", 2.93, 3.0, 0.05, 0.18, 0.0, 2.1, M["planks"], col, "props"))
    o.append(box("DoorFrameT", 2.0, 3.0, 0.05, 0.18, 2.03, 2.1, M["planks"], col, "props"))
    # Kitchen counter: concrete top on three brick piers along the north wall.
    o.append(box("Counter", 6.3, W - T, D - T - 0.62, D - T, 0.80, 0.86, M["slab"], col, "concrete_structure"))
    for k, x in enumerate((6.35, 8.0, W - T - 0.115)):
        o.append(box(f"CounterPier{k}", x, x + 0.115, D - T - 0.6, D - T, 0.008, 0.80, M["brick"], col, "masonry"))
    return o


def services(M, col):
    """Conduits, switch boxes, a distribution board, plumbing stubs, hanging bulbs + lights."""
    o = []
    # Switch boxes beside the doors, conduits from them up to the ceiling.
    for x, y, nx in ((3.86, 2.0, -1), (4.14, 3.35, 1), (3.86, 5.8, -1), (T + PL, 6.0, 1)):
        o.append(box("SwitchBox", x - 0.02 * (nx < 0), x + 0.02 * (nx > 0), y - 0.06, y + 0.06, 1.15, 1.32,
                     M["switchbox"], col, "props"))
        o.append(tube("Conduit", (x + 0.012 * nx, y, 1.32), (x + 0.012 * nx, y, H1 - SLAB - 0.02), 0.012,
                      M["conduit"], col, "props", verts=8))
    o.append(box("DistBoard", T + PL, T + PL + 0.1, 7.0, 7.4, 1.5, 2.0, M["switchbox"], col, "props"))
    for k in range(4):
        o.append(tube("BoardConduit", (T + PL + 0.05, 7.05 + 0.1 * k, 2.0), (T + PL + 0.05, 7.05 + 0.1 * k,
                                                                         H1 - SLAB - 0.02),
                      0.012, M["conduit"], col, "props", verts=8))
    # Kitchen plumbing stubs (PVC) in the north-east corner.
    for k, (x, r) in enumerate(((W - T - 0.08, 0.055), (W - T - 0.25, 0.032))):
        o.append(tube("Pipe", (x, D - T - 0.08, 0.0), (x, D - T - 0.08, H1 - SLAB), r, M["pvc"], col, "props",
                      verts=12))
    o.append(tube("PipeStub", (7.2, D - T - 0.05, 0.4), (7.2, D - T - 0.25, 0.4), 0.025, M["pvc"], col, "props",
                  verts=10))
    return o


def hanging_bulbs(M, col, scene):
    for k, (x, y) in enumerate(((2.3, 3.2), (5.4, 2.6), (8.5, 2.6), (7.6, 6.3), (2.3, 6.8))):
        tube(f"BulbCable{k}", (x, y, H1 - SLAB), (x, y, 2.3), 0.004, M["cable"], col, "props", verts=6)
        b = C.cylinder(f"Bulb{k}", 0.035, 0.09, (x, y, 2.25), verts=12, col=col, dt_class="props")
        b.data.materials.clear()
        b.data.materials.append(M["bulb"])
        cable = bpy.data.objects[f"BulbCable{k}"]
        for ob in (b, cable):  # the lamp itself must not shadow the ceiling it hangs from
            ob.visible_shadow = False
        light = bpy.data.lights.new(f"BulbLight{k}", "POINT")
        light.energy = 180.0
        light.color = (1.0, 0.86, 0.68)
        light.shadow_soft_size = 0.05
        lo = bpy.data.objects.new(f"BulbLight{k}", light)
        scene.collection.objects.link(lo)
        lo.location = (x, y, 2.17)


def first_floor(M, col, rng):
    o = []
    top = H1 + WALL_TOP  # columns cast to 5.55
    # Columns: six cast, two still in plywood formwork with steel clamps. Starter bars on top.
    shuttered = {4, 7}
    for k, (x0, x1, y0, y1) in enumerate(COLS):
        if k in shuttered:
            e = 0.025
            o.append(box(f"ColForm{k}", x0 - e, x1 + e, y0 - e, y1 + e, H1, top, M["plywood"], col, "formwork"))
            for z in np.arange(H1 + 0.35, top, 0.6):
                o.append(box("Clamp", x0 - e - 0.03, x1 + e + 0.03, y0 - e - 0.03, y1 + e + 0.03, z, z + 0.05,
                             M["steel"], col, "formwork"))
            zt = top
        else:
            o.append(box(f"ColF{k}", x0, x1, y0, y1, H1, top, M["column"], col, "concrete_structure"))
            zt = top
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        hx, hy = (x1 - x0) / 2 - 0.05, (y1 - y0) / 2 - 0.05
        for dx in (-hx, hx):
            for dy in (-hy, hy):
                o.append(tube("Starter", (cx + dx, cy + dy, zt), (cx + dx, cy + dy, zt + 0.8), 0.008, M["rebar"],
                              col, "rebar", verts=6))
    # Brick walls in progress (bare): west full height with a window, north stepped, south low.
    for s0, s1 in split_at_columns((T, D - T), "y", (0, T)):
        o += wall("WallW1", "y", (0, T), (s0, s1), H1, top, M["brick"], col,
                  openings_in([(5.5, 6.7, 0.9, 2.1)], s0, s1), None, M["lintel"])
    for s0, s1, h in ((0.3, 3.4, 1.20), (3.4, 4.85, 0.75)):
        o += wall("WallN1", "x", (D - T, D), (s0, s1), H1, H1 + h, M["brick"], col)
    for s0, s1, h in ((0.3, 2.0, 0.9), (3.0, 4.85, 0.9), (5.15, 7.4, 0.45)):
        o += wall("WallS1", "x", (0, T), (s0, s1), H1, H1 + h, M["brick"], col)
    # Loose bricks on the unfinished wall heads.
    for k in range(5):
        x = 3.5 + 0.24 * k
        o.append(box("LooseBrick", x, x + 0.22, D - T + 0.01, D - 0.01, H1 + 0.75, H1 + 0.825, M["brick"], col,
                     "masonry"))
    # Edge protection: posts, top and mid rails, toe boards (east edge, open north part, south low wall).
    def rail(p0, p1, z0):
        p0, p1 = np.array(p0[:2], float), np.array(p1[:2], float)
        n = max(int(np.linalg.norm(p1 - p0) / 2.0), 1)
        for i in range(n + 1):
            p = p0 + (p1 - p0) * i / n
            o.append(tube("GuardPost", (p[0], p[1], z0), (p[0], p[1], z0 + 1.1), 0.024, M["galv"], col))
        for h in (0.5, 1.0):
            o.append(tube("GuardRail", (p0[0], p0[1], z0 + h), (p1[0], p1[1], z0 + h), 0.024, M["galv"], col))
    rail((W - 0.12, 0.35), (W - 0.12, 3.8), H1)
    rail((W - 0.12, 4.2), (W - 0.12, D - 0.35), H1)
    o.append(box("ToeBoardE", W - 0.09, W - 0.06, 0.3, D - 0.3, H1, H1 + 0.15, M["planks"], col, "scaffold"))
    rail((5.2, D - 0.12), (W - 0.35, D - 0.12), H1)
    rail((7.45, 0.12), (W - 0.35, 0.12), H1)
    # Stairwell guard on the first floor and a temporary handrail along the stairs.
    ox0, ox1, oy0, oy1 = OPENING
    rail((ox1 + 0.05, oy0), (ox1 + 0.05, oy1 - 0.1), H1)
    rail((ox0 + 0.1, oy0 - 0.05), (ox1 + 0.05, oy0 - 0.05), H1)
    s = STAIR
    for y in np.linspace(s["y0"] + 0.15, s["y1"] - 0.2, 4):
        zf = (math.floor((y - s["y0"]) / s["going"]) + 1) * s["rise"]
        o.append(tube("StairPost", (s["x1"] + 0.04, y, zf), (s["x1"] + 0.04, y, zf + 1.0), 0.022, M["galv"], col))
    o.append(tube("StairRail", (s["x1"] + 0.04, s["y0"] + 0.15, s["rise"] + 0.95),
                  (s["x1"] + 0.04, s["y1"] - 0.2, H1 - s["rise"] + 0.95), 0.024, M["galv"], col))
    return o


def clutter(M, col, rng):
    """Materials and tools on both floors (kept clear of the walking route)."""
    o = []

    def bags(x, y, z, nx, ny, layers, yaw_alt=True):
        for l in range(layers):
            for i in range(nx):
                for j in range(ny):
                    rot = (l % 2) and yaw_alt
                    sx, sy = (0.45, 0.65) if not rot else (0.65, 0.45)
                    cx = x + (i + 0.5) * 0.66 + rng.uniform(-0.02, 0.02)
                    cy = y + (j + 0.5) * 0.66 + rng.uniform(-0.02, 0.02)
                    b = C.box("CementBag", (sx, sy, 0.13), (cx, cy, z + 0.065 + 0.13 * l), col=col, dt_class="props",
                              bevel=0.03)
                    b.data.materials.clear()
                    b.data.materials.append(M["bag"])
                    o.append(b)
                    o.append(box("BagPrint", cx - 0.12, cx + 0.12, cy - 0.12, cy + 0.12, z + 0.13 * (l + 1),
                                 z + 0.13 * (l + 1) + 0.002, M["bag_print"], col, "props"))

    def pallet(x, y, z, yaw=0.0):
        p = []
        for k in range(5):
            p.append(box("PalletBoard", x - 0.6, x + 0.6, y - 0.5 + k * 0.24, y - 0.5 + k * 0.24 + 0.1, z + 0.1,
                         z + 0.12, M["planks"], col, "props"))
        for k in (-0.45, 0.0, 0.45):
            p.append(box("PalletBlock", x - 0.6, x + 0.6, y + k - 0.05, y + k + 0.05, z, z + 0.1, M["planks"], col,
                         "props"))
        return p

    def bucket(x, y, z, r=0.15, h=0.33, mat=None):
        b = C.cylinder("Bucket", r, h, (x, y, z + h / 2), verts=16, col=col, dt_class="props")
        b.data.materials.clear()
        b.data.materials.append(mat or M["bucket"])
        o.append(b)

    def sheets(x0, x1, y0, y1, z, n, mat, t=0.018):
        for k in range(n):
            dx, dy = rng.uniform(-0.03, 0.03, 2)
            o.append(box("Sheet", x0 + dx, x1 + dx, y0 + dy, y1 + dy, z + k * t, z + (k + 1) * t, mat, col, "props"))

    def ladder(x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        for side in (-0.22, 0.22):
            for lean in (-0.35, 0.35):
                p0 = (x + c * lean - s * side, y + s * lean + c * side, 0.0)
                p1 = (x - s * side, y + c * side, 1.75)
                o.append(tube("LadderLeg", p0, p1, 0.022, M["galv"], col, "props"))
        for k in range(1, 6):
            z = k * 0.3
            f = 0.35 * (1 - z / 1.75)
            for lean in (-f, f):
                o.append(tube("LadderRung", (x + c * lean + s * 0.22, y + s * lean - c * 0.22, z),
                              (x + c * lean - s * 0.22, y + s * lean + c * 0.22, z), 0.015, M["galv"], col, "props"))

    def tripod_lamp(x, y):
        for k in range(3):
            a = 2 * math.pi * k / 3
            o.append(tube("TripodLeg", (x + 0.35 * math.cos(a), y + 0.35 * math.sin(a), 0.0), (x, y, 1.3), 0.012,
                          M["yellow"], col, "props"))
        o.append(box("WorkLamp", x - 0.13, x + 0.13, y - 0.05, y + 0.05, 1.3, 1.52, M["yellow"], col, "props"))

    def rebar_bundle(x0, x1, y, z, n=10):
        for k in range(n):
            yy = y + (k % 5) * 0.025
            zz = z + 0.008 + (k // 5) * 0.02
            o.append(tube("RebarBar", (x0 + rng.uniform(0, 0.1), yy, zz), (x1 - rng.uniform(0, 0.1), yy, zz), 0.008,
                          M["rebar"], col, "rebar", verts=6))

    def wheelbarrow(x, y, z, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        def p(u, v, w):
            return (x + c * u - s * v, y + s * u + c * v, z + w)
        tray = C.box("Barrow", (0.8, 0.6, 0.28), p(0.0, 0.0, 0.5), rot=(0, 0, yaw), col=col, dt_class="equipment")
        tray.data.materials.clear()
        tray.data.materials.append(M["orange"])
        o.append(tray)
        o.append(tube("BarrowWheel", p(0.55, -0.05, 0.2), p(0.55, 0.05, 0.2), 0.2, M["tub"], col, "equipment", 16))
        for v in (-0.25, 0.25):
            o.append(tube("BarrowHandle", p(0.45, v, 0.35), p(-0.85, v * 1.3, 0.6), 0.02, M["steel"], col, "equipment"))
            o.append(tube("BarrowLeg", p(-0.3, v, 0.36), p(-0.32, v, 0.0), 0.02, M["steel"], col, "equipment"))

    # ---- ground floor
    # Living room: OSB sheets, paint buckets, a work lamp, a mixing tub.
    if STATE in ("day2", "day3"):
        rng.uniform(-0.03, 0.03, (10, 2))  # same random draws as day 1, so later shapes do not change
        for x, y in ((6.6, 2.5), (6.95, 2.7), (6.65, 2.95)):
            bucket(x, y, 0.0)
    else:
        sheets(6.3, 7.5, 2.1, 3.3, 0.0, 10, M["osb"])
        for k, (x, y) in enumerate(((8.1, 2.4), (8.4, 2.6), (8.15, 2.8))):
            bucket(x, y, 0.0)
    tripod_lamp(5.6, 3.0)
    if STATE != "day3":
        o.append(box("MixTub", 7.7, 8.5, 3.2, 3.8, 0.0, 0.25, M["tub"], col, "props"))
    # Hall: cement bags against the partition (clear of the route), a ladder.
    bags(3.2, 3.8, 0.0, 1, 2, 3)
    ladder(3.3, 7.3, 0.0)
    # Kitchen: boxes of floor tiles, pipe offcuts.
    for k in range(4 if STATE != "day3" else 0):
        x = 4.35 + 0.42 * (k % 2)
        o.append(box("TileBoxes", x, x + 0.4, 7.15, 7.75, 0.008 + 0.12 * (k // 2), 0.008 + 0.12 * (k // 2 + 1),
                     M["cardboard"], col, "props"))
    for k in range(3):
        o.append(tube("PipeOffcut", (6.6, 5.4 + 0.12 * k, 0.06), (8.2, 5.5 + 0.12 * k, 0.06), 0.05, M["pvc"], col,
                      "props", 12))

    # ---- first floor
    z = H1
    if STATE not in ("day2", "day3"):
        o += pallet(7.5, 2.6, z)
        o.append(box("BrickStack", 6.95, 8.05, 2.15, 3.05, z + 0.12, z + 0.85, M["brick"], col, "masonry"))
    o += pallet(5.4, 2.6, z)
    bags(4.75, 2.0, z + 0.12, 2, 2, 2)
    mound("SandPile", 0.8, 0.5, (7.4, 5.0, z), M["sand"], col, rng)
    o.append(box("MortarTub1", 6.4, 7.2, 3.6, 4.2, z, z + 0.25, M["tub"], col, "props"))
    rebar_bundle(3.0, 8.0, 6.05, z)
    sheets(2.9, 5.3, 3.6, 4.2, z, 8, M["plywood"])
    for k in range(4):  # timber battens
        o.append(box("Batten", 2.9, 5.9, 4.5 + 0.11 * k, 4.58 + 0.11 * k, z, z + 0.05, M["planks"], col, "props"))
    for k in range(3):  # adjustable steel props lying down
        o.append(tube("SteelProp", (3.0, 5.62 + 0.09 * k, z + 0.04), (6.0, 5.62 + 0.09 * k, z + 0.04), 0.03, M["steel"],
                      col, "formwork"))
    wheelbarrow(3.6, 5.25, z, 0.0)
    bucket(3.4, 2.4, z, mat=M["tub"])
    bucket(3.75, 2.3, z)
    if STATE in ("day2", "day3"):
        rng = np.random.default_rng(99)  # bags() reads rng at call time; keeps day-1 draws untouched
        bags(7.85, 3.3, z, 1, 1, 3)
    return o


def outside(M, col, rng):
    o = []
    o.append(box("Ground", -7.0, 18.0, -7.0, 15.0, GROUND - 0.3, GROUND, M["mud"], col, "ground"))
    # Open land beyond the fence (the Mid-360 reaches ~40 m), slightly lower so it never pokes through.
    for nm, x0, x1, y0, y1 in (("LandS", -60, 70, -60, -7), ("LandN", -60, 70, 15, 70),
                               ("LandW", -60, -7, -7, 15), ("LandE", 18, 70, -7, 15)):
        o.append(box(nm, x0, x1, y0, y1, GROUND - 0.32, GROUND - 0.02, M["laterite"], col, "ground"))
    # Site fence: corrugated sheets on all four sides, a gap in the south for the gate.
    fz = (GROUND, GROUND + 2.0)
    for nm, x0, x1, y0, y1 in (("FenceN", -6.9, 17.9, 14.85, 14.9), ("FenceW", -6.9, -6.85, -6.9, 14.9),
                               ("FenceE", 17.85, 17.9, -6.9, 14.9), ("FenceS1", -6.9, 1.0, -6.9, -6.85),
                               ("FenceS2", 5.0, 17.9, -6.9, -6.85)):
        o.append(box(nm, x0, x1, y0, y1, *fz, M["corrugated"], col, "fence"))
    # Scaffold along the south and east faces: standards, ledgers, transoms, boards at two lifts.
    def scaffold_run(p0, p1, out):
        p0, p1, out = np.array(p0, float), np.array(p1, float), np.array(out, float)
        n = max(int(round(np.linalg.norm(p1 - p0) / 2.0)), 1)
        for i in range(n + 1):
            p = p0 + (p1 - p0) * i / n
            for d in (0.0, 1.0):
                q = p + out * (0.25 + 0.8 * d)
                o.append(tube("Standard", (q[0], q[1], GROUND), (q[0], q[1], 6.6), 0.024, M["galv"], col))
        for zl in (1.0, 2.1, 4.1, 5.6):
            for d in (0.0, 1.0):
                a, b = p0 + out * (0.25 + 0.8 * d), p1 + out * (0.25 + 0.8 * d)
                o.append(tube("Ledger", (a[0], a[1], zl), (b[0], b[1], zl), 0.024, M["galv"], col))
        for zl in (2.1, 4.1):
            a, b = p0 + out * 0.2, p1 + out * 0.2
            for k in range(3):
                off = out * (0.3 + 0.25 * k)
                c0, c1 = a + off, b + off
                o.append(box("ScaffoldBoard", min(c0[0], c1[0]) - 0.11 * abs(out[0]), max(c0[0], c1[0]) + 0.11 * abs(out[0]),
                             min(c0[1], c1[1]) - 0.11 * abs(out[1]), max(c0[1], c1[1]) + 0.11 * abs(out[1]),
                             zl + 0.025, zl + 0.063, M["planks"], col, "scaffold"))
    scaffold_run((-0.4, 0.0), (W + 0.4, 0.0), (0.0, -1.0))
    scaffold_run((W, 0.0), (W, D), (1.0, 0.0))
    # Material yard.
    mound("SandHeap", 1.7, 1.0, (13.5, 2.0, GROUND), M["sand"], col, rng)
    mound("AggregateHeap", 1.5, 0.9, (13.8, 6.5, GROUND), M["aggregate"], col, rng)
    mound("Spoil", 2.2, 1.1, (-3.5, 11.5, GROUND), M["laterite"], col, rng)
    for k in range(3 if STATE != "day3" else 2):
        o.append(box("BrickYard", 11.8 + 1.15 * k, 12.9 + 1.15 * k, -3.6, -2.6, GROUND, GROUND + 0.9, M["brick"], col,
                     "masonry"))
    o.append(box("BlockStack", 12.0, 13.2, 10.0, 11.0, GROUND, GROUND + (1.8 if STATE == "day3" else 1.0), M["blocks"], col, "masonry"))
    # Concrete mixer: drum on a frame.
    drum = C.cylinder("MixerDrum", 0.45, 0.9, (-3.0, 3.0, GROUND + 1.05), rot=(0.0, math.radians(60), 0.0), verts=20,
                      col=col, dt_class="equipment")
    drum.data.materials.clear()
    drum.data.materials.append(M["orange"])
    o.append(drum)
    o.append(box("MixerFrame", -3.6, -2.4, 2.6, 3.4, GROUND, GROUND + 0.55, M["steel"], col, "equipment"))
    for x in (-3.5, -2.5):
        o.append(tube("MixerWheel", (x, 2.5, GROUND + 0.25), (x, 2.4, GROUND + 0.25), 0.25, M["tub"], col, "equipment", 16))
    # Skip, water drums, a timber stack.
    sy = (-1.5, 0.2) if STATE in ("day2", "day3") else (6.5, 8.2)
    o.append(box("Skip", -5.5, -3.0, *sy, GROUND, GROUND + 1.2, M["checker"], col, "equipment"))
    for k in range(2):
        d = C.cylinder("WaterDrum", 0.3, 0.9, (-1.8 + 0.65 * k, 9.6, GROUND + 0.45), verts=20, col=col,
                       dt_class="props")
        d.data.materials.clear()
        d.data.materials.append(M["blue"])
        o.append(d)
    for k in range(5):
        o.append(box("TimberStack", 12.0, 16.0, 12.5 + 0.13 * k, 12.6 + 0.13 * k, GROUND, GROUND + 0.6, M["planks"],
                     col, "props"))
    o.append(box("Tarp", 11.8, 16.2, 12.4, 13.2, GROUND + 0.6, GROUND + 0.62, M["tarp"], col, "props"))
    return o


def setup_lights(scene):
    C.setup_sky(scene, sun_elevation=42.0, sun_rotation=200.0, strength=1.0)


def build_house(col, scene, seed=21):
    rng = np.random.default_rng(seed)
    M = materials()
    structure(M, col)
    ground_floor_walls(M, col)
    services(M, col)
    hanging_bulbs(M, col, scene)
    first_floor(M, col, rng)
    clutter(M, col, rng)
    outside(M, col, rng)
    setup_lights(scene)
    used = sorted({m.name for m in bpy.data.materials})
    real = [m for m in used if any(n.type == "TEX_IMAGE" for n in (bpy.data.materials[m].node_tree.nodes
                                                                    if bpy.data.materials[m].node_tree else []))]
    print(f"[house] state {STATE}")
    print(f"[house] {len(bpy.data.objects)} objects, {len(used)} materials ({len(real)} photo-textured)")
