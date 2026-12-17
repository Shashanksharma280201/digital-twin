#!/usr/bin/env python3
"""Web app server: the 3D Tiles map, the built web page and a live link to the robot.

In the simulation the "robot" is a replay of a sim run: the SLAM pose (products/traj_lidar.tum,
map frame = the twin's frame) is streamed in real time over a WebSocket, and the camera frame the
simulator rendered at that moment is served as JPEG. A real robot would publish the same two
things (localised pose + camera) instead.

    python3 server/app.py --run ~/dt_data/sim/house --port 8090
    open http://localhost:8090

Revisit (the twin updates while the robot walks): replay the second walk, placed on the existing
map, and switch each changed tile to the updated build when the robot has seen it:

    python3 server/app.py --run ~/dt_data/sim/house_day2 --tiles ~/dt_data/sim/house/web/v1 \
        --update ~/dt_data/sim/house/updates/day2

Site (every run merged into one master twin, sim/site_update.sh): a timeline of the runs; picking
one replays that walk on the twin as it was before it, its changes switching in as they are seen:

    python3 server/app.py --site ~/dt_data/sim/house/site

Messages on /ws (JSON):
  server -> client  {"type": "pose", "t": s, "p": [x,y,z], "q": [x,y,z,w], "frame": i}   (20 Hz)
                    {"type": "missions", "goals": [...]}
                    {"type": "hello", "rig": {...}, "duration": s, "live": {...}}
                    {"type": "map_update", "version": n, "t": s}   (a tile switched: reload tileset)
  client -> server  {"type": "goal", "p": [x,y,z]} | {"type": "clear_goals"}
                    {"type": "play", "on": bool} | {"type": "seek", "t": s} | {"type": "speed", "x": f}
                    {"type": "version", "n": k, "at_end": bool}   (site: show run k)
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import uvicorn
import yaml
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import Response
from fastapi.staticfiles import StaticFiles

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from livemap import LiveMap  # noqa: E402


class Replay:
    """Real-time replay of a recorded trajectory, with play / pause / seek / speed."""

    def __init__(self, tum: Path, epoch0: float, T: np.ndarray | None = None):
        from scipy.spatial.transform import Rotation as R
        d = np.loadtxt(tum, comments="#")
        self.t = d[:, 0] - epoch0  # seconds since the sim clock's zero (camera frame i is at i * dt)
        self.p, self.q = d[:, 1:4], d[:, 4:8]
        if T is not None:  # walk placed on another map (dtp update's T_base_new)
            self.p = self.p @ T[:3, :3].T + T[:3, 3]
            self.q = (R.from_matrix(T[:3, :3]) * R.from_quat(self.q)).as_quat()
        self.playing, self.speed = True, 1.0
        self._t0_wall, self._t0_sim = time.monotonic(), float(self.t[0])

    @property
    def duration(self) -> float:
        return float(self.t[-1])

    def now(self) -> float:
        if not self.playing:
            return self._t0_sim
        s = self._t0_sim + (time.monotonic() - self._t0_wall) * self.speed
        if s > self.t[-1]:  # loop
            self.seek(float(self.t[0]))
            return self._t0_sim
        return s

    def seek(self, s: float):
        self._t0_sim = float(np.clip(s, self.t[0], self.t[-1]))
        self._t0_wall = time.monotonic()

    def set_playing(self, on: bool):
        self._t0_sim, self._t0_wall, self.playing = self.now(), time.monotonic(), on

    def set_speed(self, x: float):
        self._t0_sim, self._t0_wall, self.speed = self.now(), time.monotonic(), float(np.clip(x, 0.1, 10))

    def pose(self, s: float):
        i = int(np.clip(np.searchsorted(self.t, s), 1, len(self.t) - 1))
        a = (s - self.t[i - 1]) / max(self.t[i] - self.t[i - 1], 1e-9)
        a = float(np.clip(a, 0, 1))
        p = (1 - a) * self.p[i - 1] + a * self.p[i]
        q0, q1 = self.q[i - 1], self.q[i]
        if np.dot(q0, q1) < 0:
            q1 = -q1
        q = (1 - a) * q0 + a * q1  # nlerp is enough at 10 Hz
        return p, q / np.linalg.norm(q)


class Walk:
    """What the server shows: one walk replayed on the twin (and, revisiting, the update it made)."""

    def __init__(self, run: Path, tiles: Path, epoch0: float, camera_hz: float | None,
                 update_json: Path | None = None, tiles2: Path | None = None, *, traj: Path | None = None,
                 prefix=("v1/", "v2/"), label: str = ""):
        self.run, self.label = run, label
        self.rig = yaml.safe_load((run / "session" / "rig.yaml").read_text())
        upd = json.loads(update_json.read_text()) if update_json else None
        # a site version's own trajectory is already in the site frame; else place the walk with T
        T = np.array(upd["T_base_new"]) if upd and traj is None else None
        self.replay = Replay(traj or run / "session" / "products" / "traj_lidar.tum", epoch0, T)
        self.cam_dir = run / "camera"
        if camera_hz is None:
            ft = np.loadtxt(self.cam_dir / "frames.csv", delimiter=",", skiprows=1)[:, 1]
            camera_hz = float(round(1.0 / np.median(np.diff(ft)), 3))
        self.camera_hz = camera_hz
        # update times count from the walk's first pose; replay times from the sim clock's zero
        self.live = LiveMap(tiles, tiles2, float(self.replay.t[0]), self.replay.duration, update_json, prefix=prefix)
        rig = self.rig
        cam_names = [c["name"] for c in rig["cameras"]]
        self.n_frames = {n: len(list((self.cam_dir / n).glob("*.png"))) for n in cam_names
                         if (self.cam_dir / n).is_dir()}
        r = self.replay
        self.hello = {"type": "hello", "duration": r.duration, "start": float(r.t[0]), "label": label,
                      "rig": {"camera": rig["camera"], "cameras": [{"name": c["name"], **c["T_lidar_camera_optical"]}
                                                                   for c in rig["cameras"]]},
                      "frames": self.n_frames, "camera_hz": camera_hz,
                      "live": None if not upd else {
                          "changes": self.live.changes, "tiles": self.live.tile_status,
                          "switch_count": len(self.live.switch),
                          "summary": {k: upd[k] for k in ("old_confirmed_pct", "old_removed_m2", "result_m2", "walk_s")}}}


class Site:
    """A site folder (``dtp site``): versions v001, v002, ... each with web/ tiles built from it."""

    def __init__(self, path: Path):
        self.path = path

    @property
    def versions(self) -> list:  # re-read: the GPU server adds versions while the page is open
        return json.loads((self.path / "site.json").read_text())["versions"]

    def walk(self, n: int, epoch0: float, camera_hz: float | None) -> Walk:
        vs = self.versions
        v = vs[n - 1]
        run = Path(v["session"]).parent
        d = self.path / v["dir"]
        if n == 1:
            return Walk(run, d / "web", epoch0, camera_hz, prefix=(f"/site/{v['dir']}/web/", ""), label="Run 1")
        prev = vs[n - 2]["dir"]
        return Walk(run, self.path / prev / "web", epoch0, camera_hz, d / "products" / "update.json", d / "web",
                    traj=d / "products" / "traj_lidar.tum", prefix=(f"/site/{prev}/web/", f"/site/{v['dir']}/web/"),
                    label="Deep update" if v.get("kind") == "consolidated" else f"Run {n}")

    def timeline(self) -> list[dict]:
        out = []
        prev = None
        for v in self.versions:
            d = self.path / v["dir"]
            tiles = json.loads((d / "web" / "meta.json").read_text()).get("tiles", {}) if (d / "web" / "meta.json").exists() else {}
            row = {k: v.get(k) for k in ("version", "kind", "walks", "textured_pct", "created", "walk_s", "changes",
                                         "result_m2", "old_confirmed_pct", "seconds")}
            if prev is not None:
                diff = [u for u, t in tiles.items() if prev.get(u, {}).get("sha1") != t.get("sha1")]
                row["tiles_changed"] = len(diff)
                row["mb_changed"] = round(sum((d / "web" / u).stat().st_size for u in diff if (d / "web" / u).exists()) / 1e6, 1)
                upd = d / "products" / "update.json"
                if upd.exists():
                    row["kinds"] = {}
                    for c in json.loads(upd.read_text())["changes"]:
                        row["kinds"][c["kind"]] = row["kinds"].get(c["kind"], 0) + 1
            row["tiles"] = len(tiles)
            row["mb"] = round(sum(f.stat().st_size for f in (d / "web").rglob("*.glb")) / 1e6, 1) if (d / "web").is_dir() else None
            out.append(row)
            prev = tiles
        return out


def make_app(run: Path, tiles: Path, web: Path, epoch0: float, camera_hz: float | None,
             update: Path | None = None, site: Path | None = None, version: int | None = None) -> FastAPI:
    st = Site(site) if site else None
    cur = {"walk": None, "n": 0, "state": frozenset(), "version": None}

    def load(n: int | None):
        if st is not None:
            n = len(st.versions) if n is None else int(np.clip(n, 1, len(st.versions)))
            w = st.walk(n, epoch0, camera_hz)
        else:
            w = Walk(run, tiles, epoch0, camera_hz, update / "update.json" if update else None,
                     update / "web" if update else None)
        cur.update(walk=w, version=n, state=w.live.state(-1e9))
        cur["n"] += 1
        return w

    load(version)
    goals: list[dict] = []
    clients: set[WebSocket] = set()
    app = FastAPI()
    app.add_middleware(GZipMiddleware, minimum_size=1024, compresslevel=5)

    def hello():
        h = dict(cur["walk"].hello)
        if st is not None:
            h["site"] = {"version": cur["version"], "versions": len(st.versions)}
        return h

    async def broadcast(msg: dict):
        dead = []
        for ws in clients:
            try:
                await ws.send_text(json.dumps(msg))
            except Exception:
                dead.append(ws)
        for ws in dead:
            clients.discard(ws)

    def map_msg(s):
        return {"type": "map_update", "version": cur["n"], "t": round(s, 2), "on_v2": len(cur["state"])}

    async def pose_loop():
        while True:
            w = cur["walk"]
            s = w.replay.now()
            stt = w.live.state(s)
            if stt != cur["state"]:
                cur["state"] = stt
                cur["n"] += 1
                await broadcast(map_msg(s))
            if clients:
                p, q = w.replay.pose(s)
                await broadcast({"type": "pose", "t": round(s, 3), "p": p.round(4).tolist(),
                                 "q": q.round(6).tolist(), "frame": int(round(s * w.camera_hz)),
                                 "playing": w.replay.playing, "speed": w.replay.speed})
            await asyncio.sleep(0.05)

    @app.on_event("startup")
    async def _start():
        asyncio.create_task(pose_loop())

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()
        clients.add(ws)
        await ws.send_text(json.dumps(hello()))
        await ws.send_text(json.dumps(map_msg(cur["walk"].replay.now())))
        await ws.send_text(json.dumps({"type": "missions", "goals": goals}))
        try:
            while True:
                m = json.loads(await ws.receive_text())
                k = m.get("type")
                r = cur["walk"].replay
                if k == "goal":
                    goals.append({"id": len(goals) + 1, "p": [float(x) for x in m["p"]], "t": time.time()})
                    await broadcast({"type": "missions", "goals": goals})
                elif k == "clear_goals":
                    goals.clear()
                    await broadcast({"type": "missions", "goals": goals})
                elif k == "play":
                    r.set_playing(bool(m["on"]))
                elif k == "seek":
                    r.seek(float(m["t"]))
                elif k == "speed":
                    r.set_speed(float(m["x"]))
                elif k == "version" and st is not None:
                    speed = r.speed
                    w = await asyncio.to_thread(load, int(m["n"]))
                    w.replay.set_speed(speed)
                    if m.get("at_end"):  # show the version as it ended (every tile switched)
                        w.replay.seek(w.replay.duration - 0.5)
                        w.replay.set_playing(False)
                    await broadcast(hello())
                    await broadcast(map_msg(w.replay.now()))
        except WebSocketDisconnect:
            pass
        finally:
            clients.discard(ws)

    @app.get("/api/camera/{name}/{index}.jpg")
    def camera_frame(name: str, index: int, w: int = 640, q: int = 80):
        wk = cur["walk"]
        if name not in wk.n_frames:
            raise HTTPException(404)
        index = int(np.clip(index, 0, wk.n_frames[name] - 1))
        img = cv2.imread(str(wk.cam_dir / name / f"{index:06d}.png"), cv2.IMREAD_COLOR)
        if img is None:
            raise HTTPException(404)
        if w and w < img.shape[1]:
            img = cv2.resize(img, (w, round(img.shape[0] * w / img.shape[1])), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(np.clip(q, 30, 95))])
        # frame i of one run is not frame i of another: cache per run only
        return Response(buf.tobytes(), media_type="image/jpeg", headers={"Cache-Control": "no-cache"})

    @app.get("/api/hello")
    def get_hello():
        return hello()

    @app.get("/api/site")
    def get_site():
        if st is None:
            return {"versions": []}
        return {"current": cur["version"], "versions": st.timeline()}

    # tiles never change once built: let the browser cache them
    class CachedStatic(StaticFiles):
        async def get_response(self, path, scope):
            r = await super().get_response(path, scope)
            r.headers["Cache-Control"] = "public, max-age=86400"
            return r

    @app.get("/tiles/tileset.json")
    def tileset():
        w = cur["walk"]
        return Response(json.dumps(w.live.tileset(w.replay.now())), media_type="application/json",
                        headers={"Cache-Control": "no-store"})

    @app.get("/tiles/meta.json")
    def meta():
        return {k: v for k, v in cur["walk"].live.meta1.items() if k != "tiles"}

    if st is not None:
        app.mount("/site", CachedStatic(directory=site), name="site")
    else:
        app.mount("/tiles/v1", CachedStatic(directory=tiles), name="tiles_v1")
        if update:
            app.mount("/tiles/v2", CachedStatic(directory=update / "web"), name="tiles_v2")
    class PageStatic(StaticFiles):  # the page itself is never cached (its scripts have hashed names)
        async def get_response(self, path, scope):
            r = await super().get_response(path, scope)
            if not path.startswith("assets/"):
                r.headers["Cache-Control"] = "no-cache"
            return r

    if web.is_dir():
        app.mount("/", PageStatic(directory=web, html=True), name="web")
    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, default=Path.home() / "dt_data/sim/house")
    ap.add_argument("--tiles", type=Path, default=None, help="tiles of the twin; default RUN/web/v1")
    ap.add_argument("--update", type=Path, default=None,
                    help="dtp update output (update.json + web/ tiles built from it): live revisit mode")
    ap.add_argument("--site", type=Path, default=None,
                    help="site folder (dtp site): every run's version, switchable from the page's timeline")
    ap.add_argument("--version", type=int, default=None, help="with --site: version shown first (default latest)")
    ap.add_argument("--web", type=Path, default=HERE.parent / "web" / "dist")
    ap.add_argument("--epoch0", type=float, default=1760000000.0, help="sim clock zero (camera frame 0)")
    ap.add_argument("--camera-hz", type=float, default=None, help="default: from RUN/camera/frames.csv")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8090)
    a = ap.parse_args()
    app = make_app(a.run.expanduser(), (a.tiles or a.run / "web" / "v1").expanduser(), a.web, a.epoch0, a.camera_hz,
                   a.update.expanduser() if a.update else None, a.site.expanduser() if a.site else None, a.version)
    uvicorn.run(app, host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
