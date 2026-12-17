"""Session-level steps behind the ``dtp`` CLI (design doc §10). Each writes into ``products/``."""

from __future__ import annotations

import json
import logging
from pathlib import Path

import numpy as np

from . import align as align_mod
from . import clean as clean_mod
from . import colmap as colmap_mod
from . import diff as diff_mod
from .geometry import Trajectory, transform_points
from .io import CAMERA_INFO_TOPIC, IMAGE_TOPIC, ODOM_TOPIC, POINTS_TOPIC, Bag, read_laz, write_copc, write_laz
from .mapping import build_map, scans_to_world
from .session import Session
from .traj import from_glim_dump, from_odometry

log = logging.getLogger("dtp")


def info(path: str | Path) -> dict:
    s = Session(path)
    with Bag(s.bag) as bag:
        return bag.info()


def traj(session: Session, source: str = "fastlio", glim_dump: str | Path | None = None,
         odom_topic: str = ODOM_TOPIC) -> Trajectory:
    if source == "glim":
        dump = Path(glim_dump) if glim_dump else session.path / "glim_dump"
        tr = from_glim_dump(dump)
    elif source == "fastlio":
        tr = from_odometry(session.bag, session.rig, odom_topic)
    else:
        raise ValueError(f"unknown trajectory source {source!r}")
    tr.to_tum(session.traj_path)
    (session.products / "traj_lidar_odom.tum").unlink(missing_ok=True)  # stale `dtp refine` input
    log.info("trajectory: %d poses, %.1f s -> %s", len(tr.stamps), tr.end - tr.start, session.traj_path)
    return tr


def load_traj(session: Session) -> Trajectory:
    if not session.traj_path.exists():
        raise FileNotFoundError(f"{session.traj_path} missing; run `dtp traj` first")
    return Trajectory.from_tum(session.traj_path)


def world_scans(session: Session, topic: str = POINTS_TOPIC, deskew: bool = True, every: int = 1,
                min_range: float = 0.3, max_range: float = 60.0):
    tr = load_traj(session)
    with Bag(session.bag) as bag:
        yield from scans_to_world(bag.scans(topic), tr, deskew=deskew, every=every,
                                  min_range=min_range, max_range=max_range)


def cache_dir(session: Session) -> Path:
    return session.products / "cache"


def ingest(session: Session, topic: str = POINTS_TOPIC, odom_topic: str = ODOM_TOPIC, workers: int = 8,
           drop_mixed: bool = True) -> dict:
    """Read the bag once: scan cache (products/cache) + FAST-LIO trajectory (traj_lidar.tum)."""
    from . import ringcal as ringcal_mod
    from .cache import ingest as ingest_cache

    cache, tr, stats = ingest_cache(session.bag, cache_dir(session), session.rig.T_lidar_imu, topic, odom_topic,
                                    workers, drop_mixed=drop_mixed,
                                    ring_calib=ringcal_mod.load(session.path / ringcal_mod.CALIB_NAME))
    if tr is not None:
        tr.to_tum(session.traj_path)
        (session.products / "traj_lidar_odom.tum").unlink(missing_ok=True)
        stats["trajectory_s"] = round(tr.end - tr.start, 1)
    log.info("ingest: %s -> %s", stats, cache.dir)
    return stats


def cached_world_scans(session: Session, tr: Trajectory, every: int = 1, deskew: bool = True,
                       min_range: float = 0.3, max_range: float = 60.0, downsample: float | None = None):
    """WorldScans from the scan cache, transformed (and optionally voxel-downsampled) on the GPU.

    With ``downsample`` the scans carry no intensity (registration input).
    """
    import torch

    from . import gpu
    from .cache import ScanCache
    from .mapping import WorldScan

    cache = ScanCache(cache_dir(session))
    gt = gpu.GpuTrajectory(tr)
    for sel, st, pts in cache.batches(every=every, max_scans=64):
        r = np.linalg.norm(pts[:, :3], axis=1)
        keep = (r >= min_range) & (r <= max_range) & tr.covers(st)
        scan_of = np.repeat(np.arange(len(sel)), cache.offsets[sel + 1] - cache.offsets[sel])[keep]
        if not keep.any():
            continue
        xyz, _, inten = gpu.to_world(gt, st[keep], pts[keep], deskew)
        if downsample:
            xyz, sid = gpu.downsample_per_scan(xyz, torch.as_tensor(scan_of, device=xyz.device), downsample)
            scan_of = sid.cpu().numpy()
            inten = torch.zeros(len(xyz), device=xyz.device)
        counts = np.bincount(scan_of, minlength=len(sel))
        xyz, inten = xyz.cpu().numpy().astype(np.float64), inten.cpu().numpy()
        mids = np.clip(cache.stamps[sel] + 0.05, tr.start, tr.end)
        poses = tr.interpolate(mids)
        bounds = np.concatenate([[0], np.cumsum(counts)])
        for k in range(len(sel)):
            if counts[k]:
                a, b = bounds[k], bounds[k + 1]
                yield WorldScan(float(mids[k]), xyz[a:b], inten[a:b], poses[k, :3, 3].copy(), poses[k])


def ringcal(session: Session, topic: str = POINTS_TOPIC, every: int = 12) -> dict:
    """Learn per-ring range and elevation offsets against mesh.ply; writes SESSION/ring_calib.json.

    Reads the raw scans from the bag, so re-running it after a calibrated fuse replaces the
    calibration rather than stacking on it. The next ``ingest`` applies it.
    """
    from itertools import islice

    import open3d as o3d

    from . import ringcal as ringcal_mod

    tr = load_traj(session)
    mesh = o3d.io.read_triangle_mesh(str(session.products / "mesh.ply"))
    with Bag(session.bag) as bag:
        calib = ringcal_mod.estimate(islice(bag.scans(topic), 0, None, every), tr, mesh)
    ringcal_mod.save(session.path / ringcal_mod.CALIB_NAME, calib)
    dr, de = np.asarray(calib["range_m"]), np.asarray(calib["elev_rad"])
    stats = {"rings": int(np.count_nonzero(calib["points"])), "points": int(sum(calib["points"])),
             "range_std_mm": round(float(dr.std() * 1000), 2), "range_max_mm": round(float(np.abs(dr).max() * 1000), 2),
             "elev_std_deg": round(float(np.degrees(de.std())), 4)}
    log.info("ringcal: %s", stats)
    return stats


def refine(session: Session, topic: str = POINTS_TOPIC, every: int = 2, loop_radius: float = 2.0) -> dict:
    """Pose-graph refinement with loop closures; keeps the odometry as products/traj_lidar_odom.tum."""
    from . import refine as refine_mod

    odom_path = session.products / "traj_lidar_odom.tum"
    if not odom_path.exists():
        session.traj_path.replace(odom_path)
    tr = Trajectory.from_tum(odom_path)
    from .cache import ScanCache

    if ScanCache.exists(cache_dir(session)):
        kfs = refine_mod.build_keyframes(cached_world_scans(session, tr, every, downsample=0.025))
    else:
        with Bag(session.bag) as bag:
            kfs = refine_mod.build_keyframes(scans_to_world(bag.scans(topic), tr, deskew=True, every=every))
    if len(kfs) < 2:  # the rig barely moved: nothing to optimise, keep the odometry
        tr.to_tum(session.traj_path)
        log.info("refine: skipped, only %d keyframe(s)", len(kfs))
        return {"keyframes": len(kfs), "skipped": True}
    opt, stats = refine_mod.optimise(kfs, loop_radius=loop_radius)
    stamps = np.array([k.stamp for k in kfs])
    refined = refine_mod.apply_correction(tr, stamps, np.array([k.pose for k in kfs]), opt)
    refined.to_tum(session.traj_path)
    shift = np.linalg.norm(opt[:, :3, 3] - np.array([k.pose[:3, 3] for k in kfs]), axis=1)
    stats["max_keyframe_shift_m"] = round(float(shift.max()), 3)
    log.info("refine: %s -> %s", stats, session.traj_path)
    return stats


def build(session: Session, topic: str = POINTS_TOPIC, voxel: float = 0.05, deskew: bool = True,
          min_range: float = 0.3, max_range: float = 60.0, copc: bool = False) -> Path:
    xyz, intensity, counts = build_map(world_scans(session, topic, deskew, 1, min_range, max_range), voxel)
    out = write_laz(session.map_path, xyz, intensity, extra={"hits": counts.astype(np.uint32)})
    log.info("map: %d points -> %s", len(xyz), out)
    if copc and not write_copc(out, out.with_suffix("").with_suffix(".copc.laz")):
        log.warning("PDAL not installed; skipped COPC")
    return out


def fuse(session: Session, voxel: float = 0.02, mesh_voxel: float = 0.02, trunc: float | None = None,
         min_weight: float = 3.0, self_zone: float = 0.8, max_range: float = 30.0, mesh: bool = True,
         min_fragment: int = 2000, min_hits: int = 3, max_tile_voxels: int = 150_000_000,
         fill_voxel: float | None = 0.05, fill_min_weight: float = 2.0) -> dict:
    """GPU: deskew every cached scan once, building the voxel map and the TSDF mesh together.

    Writes map.laz (``voxel`` centroids) and mesh.ply (marching cubes on the averaged TSDF, small
    disconnected fragments removed). ``self_zone`` drops returns from the operator and the rig.
    The mesh is built tile by tile, so a whole site keeps ``mesh_voxel``; holes where too few
    returns landed are filled from a coarser ``fill_voxel`` pass (None: no filling).

    Each voxel counts once in the map, so a voxel holding one stray return weighs as much as one
    holding a thousand good ones. Voxels with fewer than ``min_hits`` returns go to map_loose.laz,
    so nothing is lost. In the sim this beat a distance-to-mesh filter on every score: a mesh has
    holes, and that filter removed real surfaces there.
    """
    import time

    from . import gpu
    from .cache import ScanCache

    t_start = time.time()
    tr = load_traj(session)
    cache = ScanCache(cache_dir(session))
    gt = gpu.GpuTrajectory(tr)
    dev = gt.dev

    def batches(every=1):
        for sel, st, pts in cache.batches(every=every):
            r = np.linalg.norm(pts[:, :3], axis=1)
            keep = (r >= self_zone) & (r <= max_range) & tr.covers(st)
            if keep.any():
                yield gpu.to_world(gt, st[keep], pts[keep])

    vm = gpu.VoxelMap(voxel, dev)
    for xyz, _, inten in batches():
        vm.add(xyz, inten)
    map_xyz, map_inten, counts = vm.result()
    del vm
    loose = counts < min_hits
    write_laz(session.products / "map_loose.laz", map_xyz[loose], map_inten[loose],
              extra={"hits": counts[loose].astype(np.uint32)})
    write_laz(session.map_path, map_xyz[~loose], map_inten[~loose], extra={"hits": counts[~loose].astype(np.uint32)})
    stats = {"map_points": int((~loose).sum()), "map_loose_points": int(loose.sum())}
    if mesh:
        import open3d as o3d

        sample = torch_cat_cpu(xyz for xyz, _, _ in batches(every=20))
        m, removed, ntiles = _tsdf_mesh(batches, sample, dev, mesh_voxel, trunc or 3 * mesh_voxel, min_weight,
                                        min_fragment, max_tile_voxels)
        stats |= {"mesh_triangles_fine": len(m.triangles), "fragments_removed": removed, "tsdf_voxel": mesh_voxel,
                  "tsdf_tiles": ntiles}
        if fill_voxel:
            # Sparsely seen surfaces (floor under furniture, ground and fences far off) have too few
            # returns per 2 cm voxel to pass min_weight and stay open. A coarser pass sees them, and
            # its triangles go in only where the fine mesh has no surface within 1.5 coarse voxels.
            coarse, _, _ = _tsdf_mesh(batches, sample, dev, fill_voxel, 3 * fill_voxel, fill_min_weight,
                                      min_fragment, max_tile_voxels)
            m, added = _fill_holes(m, coarse, 1.5 * fill_voxel)
            stats |= {"fill_voxel": fill_voxel, "fill_triangles": added}
        m.compute_vertex_normals()
        o3d.io.write_triangle_mesh(str(session.products / "mesh.ply"), m)
        stats |= {"mesh_vertices": len(m.vertices), "mesh_triangles": len(m.triangles)}
    stats["seconds"] = round(time.time() - t_start, 1)
    log.info("fuse: %s", stats)
    return stats


def _tsdf_mesh(batches, sample, dev, voxel, trunc, min_weight, min_fragment, max_tile_voxels):
    """TSDF mesh of every scan, tile by tile (``gpu.tsdf_tiles``), seams welded, small fragments
    dropped -> (open3d mesh, fragments removed, tiles meshed)."""
    import open3d as o3d

    from . import gpu

    lo, hi = np.percentile(sample, 0.05, axis=0) - trunc, np.percentile(sample, 99.95, axis=0) + trunc
    parts, ntiles = [], 0
    for tlo, tdims in gpu.tsdf_tiles(lo, hi, voxel, max_tile_voxels):
        thi = tlo + (tdims - 1) * voxel
        if ((sample >= tlo - trunc) & (sample <= thi + trunc)).all(1).sum() < 50:
            continue  # nothing was seen there
        ntiles += 1
        tsdf = gpu.Tsdf(tlo, None, voxel, trunc, dev, dims=tdims)
        for xyz, origin, _ in batches():
            tsdf.integrate(xyz, origin)
        try:
            parts.append(tsdf.mesh(min_weight))
        except (ValueError, RuntimeError):  # no surface in this tile
            pass
        del tsdf
        if dev.type == "cuda":
            import torch

            torch.cuda.empty_cache()
    off = np.cumsum([0] + [len(v) for v, _ in parts])
    verts = np.concatenate([v for v, _ in parts]) if parts else np.empty((0, 3))
    faces = np.concatenate([f + o for (_, f), o in zip(parts, off)]) if parts else np.empty((0, 3), int)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces))
    m.merge_close_vertices(voxel * 1e-3)  # weld the seams between tiles
    m.remove_duplicated_triangles()
    m.remove_degenerate_triangles()
    if len(m.triangles) == 0:
        return m, 0, ntiles
    clusters, sizes, _ = m.cluster_connected_triangles()
    clusters, sizes = np.asarray(clusters), np.asarray(sizes)
    m.remove_triangles_by_mask(sizes[clusters] < min_fragment)
    m.remove_unreferenced_vertices()
    return m, int((sizes < min_fragment).sum()), ntiles


def _fill_holes(fine, coarse, gap: float):
    """``fine`` plus the triangles of ``coarse`` whose corners are all further than ``gap`` from it."""
    import open3d as o3d

    Vf, Ff = np.asarray(fine.vertices), np.asarray(fine.triangles)
    Vc, Fc = np.asarray(coarse.vertices), np.asarray(coarse.triangles)
    if len(Fc) == 0 or len(Ff) == 0:
        return (fine if len(Ff) else coarse), (0 if len(Ff) else len(Fc))
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.core.Tensor(Vf.astype(np.float32)), o3d.core.Tensor(Ff.astype(np.uint32)))
    d = scene.compute_distance(o3d.core.Tensor(Vc.astype(np.float32))).numpy()
    add = (d[Fc] > gap).all(1)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(np.concatenate([Vf, Vc])),
                                  o3d.utility.Vector3iVector(np.concatenate([Ff, Fc[add] + len(Vf)])))
    m.remove_unreferenced_vertices()
    return m, int(add.sum())


def torch_cat_cpu(tensors) -> np.ndarray:
    import torch

    return torch.cat(list(tensors)).cpu().numpy()


def polish(session: Session, every: int = 5, max_corr: float = 0.05) -> dict:
    """Align sampled scans to the fused surface (mesh.ply) and update traj_lidar.tum."""
    import open3d as o3d

    from . import refine as refine_mod

    tr = load_traj(session)
    mesh = o3d.io.read_triangle_mesh(str(session.products / "mesh.ply"))
    surface = np.asarray(mesh.sample_points_uniformly(min(3_000_000, 4 * len(mesh.vertices))).points)
    new, stats = refine_mod.polish(tr, cached_world_scans(session, tr, every, min_range=0.8, max_range=30.0,
                                                                downsample=0.03),
                                   surface, max_corr)
    tr.to_tum(session.products / "traj_lidar_prepolish.tum")
    new.to_tum(session.traj_path)
    log.info("polish: %s -> %s", stats, session.traj_path)
    return stats


def clean(session: Session, topic: str = POINTS_TOPIC, voxel: float = 0.1, method: str = "auto",
          every: int = 2) -> tuple[Path, Path]:
    scans = list(world_scans(session, topic, True, every))
    dyn = clean_mod.dynamic_voxels(scans, voxel, method)
    xyz, attrs = read_laz(session.map_path)
    static, dynamic = clean_mod.split_points(xyz, dyn, voxel)
    a = write_laz(session.static_map_path, xyz[static], attrs["intensity"][static])
    b = write_laz(session.products / "map_dynamic.laz", xyz[dynamic], attrs["intensity"][dynamic])
    log.info("clean: %d static / %d dynamic points", static.sum(), dynamic.sum())
    return a, b


def align(ref: Session, cur: Session, coarse: bool = True, init: np.ndarray | None = None,
          max_corr: float = 0.5) -> align_mod.AlignResult:
    ref_xyz, _ = read_laz(ref.best_map())
    cur_xyz, _ = read_laz(cur.best_map())
    res = align_mod.align_maps(ref_xyz, cur_xyz, coarse=coarse, init=init, max_corr=max_corr)
    np.savetxt(cur.products / "T_ref_session.txt", res.T_ref_src, fmt="%.9f",
               header=f"ref={ref.path} fitness={res.fitness:.4f} rmse={res.rmse:.4f} converged={res.converged}")
    log.info("align: fitness %.3f rmse %.4f", res.fitness, res.rmse)
    return res


def diff(ref: Session, cur: Session, voxel: float = 0.05, use_m3c2: bool = False) -> dict:
    T_path = cur.products / "T_ref_session.txt"
    T = np.loadtxt(T_path) if T_path.exists() else np.eye(4)
    ref_xyz, _ = read_laz(ref.best_map())
    cur_xyz, _ = read_laz(cur.best_map())
    cur_xyz = transform_points(T, cur_xyz)
    res = diff_mod.voxel_diff(ref_xyz, cur_xyz, voxel)
    out = cur.products / "diff"
    out.mkdir(exist_ok=True)
    if res.added_mask.any():
        write_laz(out / "added.laz", cur_xyz[res.added_mask])
    if res.removed_mask.any():
        write_laz(out / "removed.laz", ref_xyz[res.removed_mask])
    summary = res.summary() | {"ref": str(ref.path), "session": str(cur.path)}
    if use_m3c2:
        core, dist, lod = diff_mod.m3c2(ref_xyz, cur_xyz)
        sig = np.abs(dist) > lod
        write_laz(out / "m3c2.laz", core, extra={"distance": dist.astype(np.float32),
                                                 "lodetection": lod.astype(np.float32)})
        summary["m3c2_significant_fraction"] = float(np.nanmean(sig))
    diff_mod.write_summary(out / "summary.json", summary)
    return summary


def _cameras(session: Session, names=None) -> list:
    """(index, Camera) for the rig's cameras, or the ones named in ``names``."""
    cams = list(enumerate(session.rig.cameras))
    if names:
        known = {c.name for _, c in cams}
        missing = [n for n in names if n not in known]
        if missing:
            raise ValueError(f"unknown camera(s) {missing}; rig has {sorted(known)}")
        cams = [(i, c) for i, c in cams if c.name in names]
    return cams


def _align_cache(session: Session, names=None) -> dict:
    """Where the camera alignment is saved, and what it must match to be reused."""
    from .viewalign import alignment_key

    cams = _cameras(session, names)
    return {"align_cache": session.products / "camera_align.npz",
            "align_key": alignment_key(session.traj_path, np.stack([c.T_lidar_optical for _, c in cams]),
                                       [c.time_offset for _, c in cams] + [i for i, _ in cams])}


def _rig_keyframes(session: Session, stack, tr, source: str, svo_scale: float, min_move: float, min_turn: float,
                   blur_skip: float, holdout: int, image_topic: str, info_topic: str, names=None):
    """Keyframes of every (selected) rig camera, each tagged with its camera index and K.

    The ZED camera reads the session's SVO2 when ``source`` is ``svo``; other cameras (and the ZED
    with ``bag``) read their image topics. Returns ``(keyframes, K of the first camera, stats)``.
    """
    from .viewalign import select_keyframes

    rig = session.rig
    kf, K0, stats = [], None, {}
    cams = _cameras(session, names)
    for i, c in cams:
        if not rig.camera_list:  # single camera: the topics given on the command line
            c.image_topic, c.info_topic = image_topic, info_topic
        st: dict = {}
        if source == "svo" and c.image_topic == IMAGE_TOPIC:
            from .io.svo import Svo

            svo = stack.enter_context(Svo(session.path / "zed.svo2", svo_scale))
            K, frames = svo.K, svo.images(lazy=True)
        else:
            bag = stack.enter_context(Bag(session.bag))
            K, frames = bag.camera_info(c.info_topic).K, bag.images(c.image_topic, lazy=True)
        kf += list(select_keyframes(frames, tr, c.T_lidar_optical, c.time_offset, min_move, min_turn, blur_skip,
                                    holdout, st, cam=i, K=K))
        K0 = K if K0 is None else K0
        stats[c.name] = st
    if len(stats) == 1:
        return kf, K0, next(iter(stats.values()))
    total = {k: sum(st[k] for st in stats.values()) for k in ("frames", "used", "blurred", "still")}
    return kf, K0, total | {"cameras": stats}


def colorize(session: Session, image_topic: str = IMAGE_TOPIC, info_topic: str = CAMERA_INFO_TOPIC,
             every: int = 1, max_depth: float = 15.0, source: str = "auto", svo_scale: float = 0.5,
             blur_skip: float = 0.6, sharpen: float = 2.0, use_gpu: bool = True, exposure: bool = True,
             align: bool = True, cameras=None) -> Path:
    """LiDAR map (+ mesh) + camera -> true-colour map (products/map_rgb.laz) and coloured mesh.ply.

    ``align`` (GPU path): refine every keyframe's camera pose photometrically and solve exposure /
    white balance over all keyframes together (``viewalign``) before colouring. The alignment saved
    by ``dtp texture`` (products/camera_align.npz) is reused when it matches this trajectory.
    ``cameras``: names of the rig cameras to use (default all; GPU path).

    ``source``: ``svo`` (the session's zed.svo2, every frame), ``bag`` (the image topic) or ``auto``
    (svo when present). GPU path (PyTorch): keyframes by camera motion, exposure compensation,
    best views win. CPU fallback: every ``every``-th frame sharper than ``blur_skip`` x the median.
    """
    from contextlib import ExitStack

    rig = session.rig
    T_lo = rig.lidar_to_optical
    tr = load_traj(session)
    xyz, attrs = read_laz(session.best_map())
    mesh_path = session.products / "mesh.ply"
    svo_path = session.path / "zed.svo2"
    if source == "auto":  # an SVO holding only its header (AGX wrapper v5.2.2) does not count
        source = "svo" if svo_path.exists() and svo_path.stat().st_size > 1_000_000 else "bag"
    try:
        import torch  # noqa: F401
    except ImportError:
        use_gpu = False
    with ExitStack() as stack:
        if use_gpu:
            import open3d as o3d

            from .colour import GpuColourer, colour_keyframes

            kf, K, stats = _rig_keyframes(session, stack, tr, source, svo_scale, 0.05, 4.0, blur_skip, 0,
                                          image_topic, info_topic, cameras)
            m = o3d.io.read_triangle_mesh(str(mesh_path)) if mesh_path.exists() else None
            verts = np.asarray(m.vertices) if m is not None else np.empty((0, 3))
            from . import gpu

            occ = gpu.MeshDepth(verts, np.asarray(m.triangles)) if m is not None and len(m.triangles) else None
            col = GpuColourer(np.concatenate([xyz, verts]), K, max_depth, sharpen=3.0, exposure=exposure,
                              occluder=occ)
            stats = colour_keyframes(col, kf, align=align, joint_gains=align and exposure, stats=stats,
                                     **_align_cache(session, cameras))
            del kf
            rgb_all, seen_all = col.result()
            rgb, seen = rgb_all[:len(xyz)], seen_all[:len(xyz)]
            if m is not None:
                m.vertex_colors = o3d.utility.Vector3dVector(rgb_all[len(xyz):] / 255.0)
                o3d.io.write_triangle_mesh(str(mesh_path), m)
                stats["mesh_coloured_pct"] = round(100 * float(seen_all[len(xyz):].mean()), 1)
        else:
            from collections import deque

            if source == "svo":
                from .io.svo import Svo

                svo = stack.enter_context(Svo(svo_path, svo_scale))
                K, frames = svo.K, svo.images()
            else:
                bag = stack.enter_context(Bag(session.bag))
                K, frames = bag.camera_info(info_topic).K, bag.images(image_topic)

            acc = colmap_mod.ColorAccumulator(xyz, K, max_depth, sharpen=sharpen)
            recent = deque(maxlen=31)
            stats = {"used": 0, "blurred": 0}
            for i, (stamp, bgr) in enumerate(frames):
                t = stamp + rig.camera_time_offset
                if i % every or not tr.covers(np.array([t]))[0]:
                    continue
                sh = colmap_mod.sharpness(bgr)
                recent.append(sh)
                med = float(np.median(recent))
                if len(recent) > 5 and sh < blur_skip * med:
                    stats["blurred"] += 1
                    continue
                acc.add(bgr, tr.interpolate(t)[0] @ T_lo, sharpness=float(np.clip(sh / max(med, 1e-6), 0.3, 2.0)))
                stats["used"] += 1
            rgb, seen = acc.result()
    out = session.products / "map_rgb.laz"
    write_laz(out, xyz, attrs.get("intensity"), rgb=rgb)
    stats["map_coloured_pct"] = round(100 * float(seen.mean()), 1)
    log.info("colorize (%s, %s): %s -> %s", source, "gpu" if use_gpu else "cpu", stats, out)
    return out


def _frames_seeing(kf, K, points: np.ndarray, max_depth: float, margin: float = 0.1):
    """Keyframes in whose view any of ``points`` falls (in front, within ``max_depth``, inside the
    image with a ``margin`` fraction to spare). No occlusion test: cheap, and only ever keeps more."""
    import torch

    from . import gpu

    if len(points) == 0:
        return []
    dev = gpu.device()
    P = torch.as_tensor(points[:: max(1, len(points) // 20000)], dtype=torch.float32, device=dev)
    keep = []
    for f in kf:
        h, w = f.hw
        Kf = f.K if getattr(f, "K", None) is not None else K
        u, v, z = gpu.project(P, f.T_wc, Kf)
        ok = (z > 0.05) & (z < max_depth) & (u > -margin * w) & (u < (1 + margin) * w) & \
             (v > -margin * h) & (v < (1 + margin) * h)
        if bool(ok.any()):
            keep.append(f)
    return keep


def texture(session: Session, image_topic: str = IMAGE_TOPIC, info_topic: str = CAMERA_INFO_TOPIC,
            source: str = "auto", svo_scale: float = 1.0, cell: int = 7, max_depth: float = 15.0,
            sharpen: float = 4.0, min_move: float = 0.1, min_turn: float = 8.0, blur_skip: float = 0.6,
            exposure: bool = True, holdout: int = 0, method: str = "best", align: bool = True,
            cameras=None, max_texels: int = 45_000_000, subset: np.ndarray | None = None,
            align_move: float | None = None, align_turn: float | None = None, mesh_path: Path | None = None):
    """Image-textured mesh from mesh.ply and the camera -> products/textured/mesh.obj (+ .mtl, .png).

    ``cell``: texels across each triangle's atlas cell; lowered (with a warning) until the atlas has
    at most ``max_texels``, which keeps texturing within an 8 GB GPU (~100 bytes per texel).

    ``method``: ``best`` colours each triangle from its best few views (``bestview``; sharp), ``blend``
    from a weighted blend of all views (``GpuColourer``; soft but forgiving). ``align`` refines every
    keyframe's camera pose photometrically first (``viewalign``) and saves the corrections to
    products/camera_align.npz for ``dtp colorize`` (not with ``holdout``, which scores against
    frames a normal run uses). ``best`` always uses joint gains. ``cameras``: names of the rig
    cameras to use (default all).

    ``align_move`` / ``align_turn``: spacing of the keyframes whose pose is refined (the others take
    corrections interpolated in time); default the keyframe spacing (every keyframe).

    ``mesh_path``: texture this mesh (in the session's frame) instead of products/mesh.ply.

    ``subset``: texture only these triangles of mesh.ply (the whole mesh still hides what is behind
    it) and return ``(cells, stats)``, cells (len(subset), cell, cell, 3) uint8, writing nothing:
    ``dtp update`` needs only the triangles it takes from a new walk.
    """
    from contextlib import ExitStack

    import open3d as o3d

    from . import texture as texture_mod
    from .colour import GpuColourer, colour_keyframes

    rig = session.rig
    tr = load_traj(session)
    m = o3d.io.read_triangle_mesh(str(mesh_path or session.products / "mesh.ply"))
    verts, faces = np.asarray(m.vertices), np.asarray(m.triangles)
    all_faces = faces
    if subset is not None:
        faces = all_faces[np.asarray(subset, dtype=np.int64)]
    while cell > 3 and len(faces) * len(texture_mod.texel_barycentrics(cell)[1]) > max_texels:
        cell -= 1
        log.warning("texture: %d triangles, atlas cell lowered to %d texels to fit the GPU", len(faces), cell)
    side, rc = texture_mod.atlas_layout(len(faces), cell)
    xyz, flat = texture_mod.texel_positions(verts, faces, side, rc, cell)
    svo_path = session.path / "zed.svo2"
    if source == "auto":
        source = "svo" if svo_path.exists() and svo_path.stat().st_size > 1_000_000 else "bag"
    if method not in ("best", "blend"):
        raise ValueError(f"unknown texture method {method!r}")
    with ExitStack() as stack:
        kf, K, stats = _rig_keyframes(session, stack, tr, source, svo_scale, min_move, min_turn, blur_skip,
                                      holdout, image_topic, info_topic, cameras)
        from . import gpu

        if subset is not None:  # only frames that can see a taken triangle matter (each costs a depth render)
            kf = _frames_seeing(kf, K, verts[faces].mean(1), max_depth)
            stats["keyframes_seeing_subset"] = len(kf)

        occ = gpu.MeshDepth(verts, all_faces)
        col = GpuColourer(xyz, K, max_depth, sharpen=sharpen, exposure=exposure,
                          occluder=occ if method == "blend" else None)
        if method == "blend":
            stats = colour_keyframes(col, kf, align=align, joint_gains=align and exposure, stats=stats,
                                     **(_align_cache(session, cameras) if not holdout else {}))
            rgb, seen = col.result()
        else:
            from . import bestview
            from .viewalign import align_with_cache, gain_stats, solve_gains

            if align:
                c = _align_cache(session, cameras) if not holdout and subset is None else {}
                kf, stats["align"] = align_with_cache(col.xyz, kf, K, max_depth, c.get("align_cache"),
                                                      c.get("align_key", ""), align_move or min_move,
                                                      align_turn or min_turn)
            import torch

            gains = solve_gains(col.xyz, kf, K, max_depth) if exposure else torch.ones((len(kf), 3), device=col.dev)
            stats |= gain_stats(gains)
            del col
            m.compute_triangle_normals()
            _, bary = texture_mod.texel_barycentrics(cell)
            normals = np.asarray(m.triangle_normals)
            if subset is not None:
                normals = normals[np.asarray(subset, dtype=np.int64)]
            rgb, seen, more = bestview.best_view_colours(verts, faces, normals, xyz, bary,
                                                         kf, gains, K, max_depth, occluder=occ)
            stats |= more
        del kf
    atlas = texture_mod.fill_atlas(side, flat, rgb, seen)
    if subset is not None:
        nc = side // cell
        stats |= {"method": method, "aligned": align, "texels": len(xyz), "cell": cell, "triangles": len(faces),
                  "texels_seen_pct": round(100 * float(seen.mean()), 1) if len(seen) else 0.0,
                  "seen_per_triangle": np.asarray(seen, float).reshape(len(faces), -1).mean(1)}
        return atlas.reshape(nc, cell, nc, cell, 3).swapaxes(1, 2)[rc[:, 0], rc[:, 1]], stats
    out = session.products / "textured"
    out.mkdir(exist_ok=True)
    m.triangle_uvs = o3d.utility.Vector2dVector(texture_mod.triangle_uvs(len(faces), side, rc, cell))
    m.triangle_material_ids = o3d.utility.IntVector(np.zeros(len(faces), np.int32).tolist())
    m.textures = [o3d.geometry.Image(atlas)]
    path = out / "mesh.obj"
    o3d.io.write_triangle_mesh(str(path), m, write_vertex_colors=False)
    stats |= {"method": method, "aligned": align, "texels": len(xyz), "atlas": side, "cell": cell,
              "texels_seen_pct": round(100 * float(seen.mean()), 1)}
    (out / "texture.json").write_text(json.dumps(stats, indent=2))
    log.info("texture: %s -> %s", stats, path)
    return path


def extrinsic(session: Session, frames: int = 80, points: int = 150_000, apply: bool = False) -> dict:
    """Refine T_lidar_camera_optical by photometric consistency (products/extrinsic.json).

    Frames come from zed.svo2, or from the bag's image topic when the session has no usable SVO.

    ``apply`` writes the result into the session's rig.yaml (copy the line into the profile's
    rig.yaml for future captures).
    """
    import cv2
    import yaml

    from . import extrinsic as ext
    from .io.svo import Svo

    rig = session.rig
    tr = load_traj(session)
    xyz, _ = read_laz(session.map_path)
    xyz = xyz[np.random.default_rng(0).choice(len(xyz), min(points, len(xyz)), replace=False)]
    from contextlib import ExitStack

    svo_path = session.path / "zed.svo2"
    with ExitStack() as stack:
        if svo_path.exists() and svo_path.stat().st_size > 1_000_000:
            svo = stack.enter_context(Svo(svo_path, scale=0.25))
            K, n_frames, frames_it = svo.K, svo.frames, svo.images(lazy=True)
        else:  # no usable SVO (AGX wrapper v5.2.2): the bag's image topic, downscaled to ~480 px
            bag = stack.enter_context(Bag(session.bag))
            info = bag.camera_info(CAMERA_INFO_TOPIC)
            f = 480.0 / info.width
            K = info.K * np.array([[f, 1, f], [1, f, f], [1, 1, 1]])
            n_frames = len(bag.image_stamps(IMAGE_TOPIC))
            frames_it = ((st, lambda g=g: cv2.resize(g(), None, fx=f, fy=f, interpolation=cv2.INTER_AREA))
                         for st, g in bag.images(IMAGE_TOPIC, lazy=True))
        stride = max(1, n_frames // (frames * 3))
        cand = []
        for i, (stamp, get) in enumerate(frames_it):
            t = stamp + rig.camera_time_offset
            if i % stride or not tr.covers(np.array([t]))[0]:
                continue
            bgr = get()
            cand.append((colmap_mod.sharpness(bgr), t, cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)))
    # The sharper half, spread over the capture.
    cand = [c for c in cand if c[0] >= np.percentile([c[0] for c in cand], 50)]
    pick = cand[:: max(1, len(cand) // frames)][:frames]
    views = [ext.View(cv2.GaussianBlur(g.astype(np.float32), (5, 5), 1.0), tr.interpolate(t)[0]) for _, t, g in pick]
    T, report = ext.refine_extrinsic(xyz, views, K, rig.lidar_to_optical)
    from .geometry import to_xyz_quat

    p, q = to_xyz_quat(T)
    report |= {"views": len(views), "T_lidar_camera_optical": {"xyz": p.round(4).tolist(), "quat_xyzw": q.round(6).tolist()}}
    (session.products / "extrinsic.json").write_text(json.dumps(report, indent=2))
    if apply:
        rig_path = session.path / "rig.yaml"
        data = yaml.safe_load(rig_path.read_text()) or {}
        data["T_lidar_camera_optical"] = report["T_lidar_camera_optical"]
        rig_path.write_text(yaml.safe_dump(data, sort_keys=False))
    log.info("extrinsic: %s", report)
    return report


def mesh(session: Session, topic: str = POINTS_TOPIC, voxel: float = 0.03, trunc: float = 0.09,
         min_weight: float = 3.0, every: int = 1, min_range: float = 0.3, max_range: float = 30.0) -> Path:
    """TSDF fusion of every deskewed scan (VDBFusion) -> coloured surface mesh (products/mesh.ply).

    Each voxel averages all the passes that saw it, so noise and small pose jitter cancel instead of
    piling up as thick walls; surfaces seen fewer than ``min_weight`` times are dropped.
    Vertex colours come from map_rgb.laz (run ``dtp colorize`` first), else grey.
    """
    import open3d as o3d
    import vdbfusion
    from scipy.spatial import cKDTree

    vol = vdbfusion.VDBVolume(voxel, trunc, False)
    n = 0
    for ws in world_scans(session, topic, True, every, min_range, max_range):
        vol.integrate(ws.xyz, ws.origin)
        n += 1
    verts, tris = vol.extract_triangle_mesh(True, min_weight)
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(tris))
    rgb_path = session.products / "map_rgb.laz"
    if rgb_path.exists():
        cxyz, cattrs = read_laz(rgb_path)
        _, nn = cKDTree(cxyz).query(np.asarray(verts), k=1, workers=-1)
        m.vertex_colors = o3d.utility.Vector3dVector(cattrs["rgb"][nn] / 255.0)
    m.compute_vertex_normals()
    out = session.products / "mesh.ply"
    o3d.io.write_triangle_mesh(str(out), m)
    log.info("mesh: %d scans -> %d vertices, %d triangles -> %s", n, len(verts), len(tris), out)
    return out


def colmap(session: Session, image_topic: str = IMAGE_TOPIC, info_topic: str = CAMERA_INFO_TOPIC,
           every: int = 1, min_translation: float = 0.0, min_rotation_deg: float = 0.0,
           points_voxel: float = 0.05, max_points: int = 2_000_000, out_dir: str | Path | None = None) -> Path:
    import cv2

    rig = session.rig
    T_lo = rig.lidar_to_optical
    tr = load_traj(session)
    out = Path(out_dir) if out_dir else session.products / "colmap"
    (out / "images").mkdir(parents=True, exist_ok=True)
    with Bag(session.bag) as bag:
        cam = bag.camera_info(info_topic)
        if np.abs(cam.D).max(initial=0) > 1e-6:
            log.warning("camera_info has non-zero distortion; COLMAP export assumes rectified images")
        stamps = bag.image_stamps(image_topic)
        chosen = set(colmap_mod.select_frames(stamps, tr, T_lo, rig.camera_time_offset,
                                              every, min_translation, min_rotation_deg))
        exported, for_color = [], []
        for i, (stamp, bgr) in enumerate(bag.images(image_topic)):
            if i not in chosen:
                continue
            T_wc = tr.interpolate(stamp + rig.camera_time_offset)[0] @ T_lo
            name = f"{stamp:.6f}.jpg"
            cv2.imwrite(str(out / "images" / name), bgr)
            exported.append(colmap_mod.ExportedImage(len(exported) + 1, name, stamp, T_wc))
            if len(for_color) < 200:
                for_color.append((bgr, T_wc))
    xyz, _ = read_laz(session.best_map())
    if points_voxel:
        from .mapping import voxel_downsample

        xyz = voxel_downsample(xyz, points_voxel)
    if len(xyz) > max_points:
        xyz = xyz[np.random.default_rng(0).choice(len(xyz), max_points, replace=False)]
    rgb = colmap_mod.colorize(xyz, for_color[:: max(1, len(for_color) // 50)], cam.K)
    colmap_mod.write_model(out, cam, exported, xyz, rgb)
    (out / "export.json").write_text(json.dumps({"images": len(exported), "points": len(xyz),
                                                 "camera_time_offset": rig.camera_time_offset}, indent=2))
    log.info("colmap: %d images, %d points -> %s", len(exported), len(xyz), out)
    return out
