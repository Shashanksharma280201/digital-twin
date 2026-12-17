#!/usr/bin/env python3
"""Open the web app in a real Chrome window (real GPU), measure load, orbit and robot-camera
rendering, take screenshots. Run with the server up:

    python3 tools/bench_web.py --url http://localhost:8090 --out /tmp/bench
    python3 tools/bench_web.py --gpu nvidia ...     # Chrome on the NVIDIA card (PRIME offload)
"""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

from playwright.sync_api import sync_playwright


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://localhost:8090")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--gpu", choices=["default", "nvidia"], default="default")
    ap.add_argument("--size", default="1600x900")
    ap.add_argument("--orbit-s", type=float, default=20)
    ap.add_argument("--camera-s", type=float, default=20)
    ap.add_argument("--query", default="", help="extra URL query, e.g. error=12")
    ap.add_argument("--stills", type=float, nargs="*", default=[60.0, 150.0, 250.0], help="sim times for paused stills")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    w, h = map(int, a.size.split("x"))
    env = dict(os.environ)
    if a.gpu == "nvidia":
        env |= {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"}
    res = {"gpu_request": a.gpu}
    with sync_playwright() as p:
        b = p.chromium.launch(channel="chrome", headless=False, env=env,
                              args=["--ignore-gpu-blocklist"])
        ctx = b.new_context(viewport={"width": w, "height": h})
        page = ctx.new_page()
        logs = []
        page.on("console", lambda m: logs.append(f"{m.type}: {m.text}"))
        page.on("pageerror", lambda e: logs.append(f"pageerror: {e}"))
        t0 = time.time()
        q = ("?" + a.query) if a.query else ""
        page.goto(a.url + "/" + q)
        page.wait_for_function("window.dt && window.dt.tiles.root", timeout=60000)
        res["tileset_s"] = round(time.time() - t0, 2)

        def settle(limit=90):
            t = time.time()
            quiet = 0
            while time.time() - t < limit:
                s = page.evaluate("window.dt.snapshot()")
                busy = s["tilesDownloading"] + s["tilesParsing"]
                quiet = quiet + 1 if busy == 0 else 0
                if quiet >= 4:
                    break
                time.sleep(0.25)
            return round(time.time() - t, 2)

        settle()
        res["first_view_settled_s"] = round(time.time() - t0, 2)
        time.sleep(1.2)
        res["map_idle"] = page.evaluate("window.dt.snapshot()")
        page.screenshot(path=str(a.out / "map.png"))

        page.evaluate("window.dt.setAutoOrbit(true)")
        time.sleep(a.orbit_s)
        res["map_orbit"] = page.evaluate("window.dt.snapshot()")
        page.evaluate("window.dt.setAutoOrbit(false)")
        page.screenshot(path=str(a.out / "map_orbit_end.png"))

        page.evaluate("window.dt.setMode('follow')")
        time.sleep(4)
        res["follow"] = page.evaluate("window.dt.snapshot()")
        page.screenshot(path=str(a.out / "follow.png"))

        # mission: place two goals by clicking on the map
        page.click("#addGoal")
        page.mouse.click(w * 0.45, h * 0.62)
        page.click("#addGoal")
        page.mouse.click(w * 0.58, h * 0.55)
        time.sleep(0.8)
        res["goals"] = page.eval_on_selector_all("#goalList li", "els => els.map(e => e.textContent)")
        page.screenshot(path=str(a.out / "goals.png"))

        page.evaluate("window.dt.setMode('camera')")
        settle(30)
        time.sleep(a.camera_s)
        res["camera"] = page.evaluate("window.dt.snapshot()")
        page.screenshot(path=str(a.out / "camera.png"))
        # paused stills: same moment in the simulator and in the browser
        page.evaluate("window.dt.send({type: 'play', on: false})")
        for t in a.stills:
            page.evaluate(f"window.dt.send({{type: 'seek', t: {t}}})")
            time.sleep(1.0)
            settle(30)
            time.sleep(1.5)
            page.uncheck("#overlay")
            page.screenshot(path=str(a.out / f"still_{t:05.1f}.png"))
            page.check("#overlay")
            time.sleep(0.3)
            page.screenshot(path=str(a.out / f"still_{t:05.1f}_overlay.png"))
        page.uncheck("#overlay")
        page.evaluate("window.dt.send({type: 'play', on: true})")
        res["console"] = logs[-30:]
        b.close()
    (a.out / "bench.json").write_text(json.dumps(res, indent=2))
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
