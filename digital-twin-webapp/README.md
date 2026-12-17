# digital-twin-webapp

Browser view of the digital twin with the live robot and mission goals.

```
tools/build_tiles.py   processing server: products/ (mesh.ply + textured atlas) -> 3D Tiles (root / 8 m / 4 m levels)
server/app.py          serves tiles + page, streams the robot pose (sim: SLAM trajectory replay) and camera frames
web/                   three.js + 3d-tiles-renderer page (Vite)
tools/bench_web.py     opens real Chrome, measures load / fps / downloads, takes side-by-side stills
```

Run (sim house):

```
python3 tools/build_tiles.py ~/dt_data/sim/house/session/products ~/dt_data/sim/house/web/tiles
(cd web && npm install && npx vite build)
python3 server/app.py --run ~/dt_data/sim/house --port 8090     # open http://localhost:8090
```

Uses system python3 (open3d, fast_simplification, scipy, PIL, fastapi, uvicorn, opencv) and Node 22
(the Vite build fails on Node 18).

Detail levels: root (12 cm triangles) for the whole site, mid (5 cm, 8 m columns) at medium range, and
the full 2 cm mesh (4 m columns) close up. Coarse levels carry their texture baked from the full mesh.
URL options: `?error=4` (default; pixels of error allowed before loading finer tiles, raise to 6-8 on
weak devices), `?sky=0` (dark background and grid instead of sky, ground and haze), `?cacheMB=600`.
Modes: Map, Follow robot, Robot camera (simulator frame and browser render side by side, optional overlay).
"Add goal" + click places mission goals (stored on the server, shared by all open browsers).

## Site mode: one map, a version per run

```bash
python3 server/app.py --site ~/dt_data/sim/house/site
```

`--site` serves a `dtp site` folder (`sim/site_update.sh` builds it). The "Site progress" card lists
every run with:
- the number of changes it found;
- the area it filled in;
- how many tiles it replaced.

Clicking a run shows the site as that run left it. "Replay this walk" plays that run's walk on the
map as it was before the run, and each changed tile switches over when the robot sees it.
