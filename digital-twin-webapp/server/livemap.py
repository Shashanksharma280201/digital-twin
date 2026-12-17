"""Live map: which version of every tile the browser should show at a given moment of the walk.

Two builds of the same site on the same tile grid: v1 (the twin before this walk) and v2 (after
``dtp update``). A tile whose content differs switches from v1 to v2 at the moment the walking
robot has seen it (``t_switch`` from the update); unchanged tiles stay v1, so browsers never
download them again. The tileset served to the browser is composed for the current time.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path


def _union(b1: list, b2: list) -> list:
    """Union of two axis-aligned 3D Tiles boxes (centre + half-axes along x, y, z)."""
    lo = [min(b1[i] - b1[3 + 4 * i], b2[i] - b2[3 + 4 * i]) for i in range(3)]
    hi = [max(b1[i] + b1[3 + 4 * i], b2[i] + b2[3 + 4 * i]) for i in range(3)]
    c, h = [(a + b) / 2 for a, b in zip(lo, hi)], [(b - a) / 2 for a, b in zip(lo, hi)]
    return [*c, h[0], 0, 0, 0, h[1], 0, 0, 0, h[2]]


class LiveMap:
    def __init__(self, v1: Path, v2: Path | None, t_offset: float, walk_end: float, update_json: Path | None,
                 prefix: tuple[str, str] = ("v1/", "v2/")):
        self.prefix = {"v1": prefix[0], "v2": prefix[1]}
        self.v1 = json.loads((v1 / "tileset.json").read_text())
        self.meta1 = json.loads((v1 / "meta.json").read_text())
        self.v2 = json.loads((v2 / "tileset.json").read_text()) if v2 else None
        self.meta2 = json.loads((v2 / "meta.json").read_text()) if v2 else None
        self.update = json.loads(update_json.read_text()) if update_json else None
        self.switch: dict[str, float] = {}  # uri -> sim time when it changes to v2
        self.changes, self.tile_status = [], []
        if self.v2 is None:
            return
        i1, i2 = self.meta1.get("tiles", {}), self.meta2.get("tiles", {})
        changes = (self.update or {}).get("changes", [])
        boxes = {}
        for ts in (self.v1, self.v2):
            for mid in ts["root"]["children"]:
                for n in [mid] + mid["children"]:
                    b = n["boundingVolume"]["box"]
                    lo = [b[i] - b[3 + 4 * i] for i in range(3)]
                    hi = [b[i] + b[3 + 4 * i] for i in range(3)]
                    boxes[n["content"]["uri"]] = (lo, hi)

        def hits(uri, c):
            lo, hi = boxes.get(uri, ([1e9] * 3, [-1e9] * 3))
            ends = [(c["lo"], c["hi"])] + ([(c["to_lo"], c["to_hi"])] if c.get("to_lo") else [])
            return any(all(a[i] <= h[i] and l[i] <= b[i] for i in range(3)) for a, b in ends for l, h in [(lo, hi)])

        for uri in set(i1) | set(i2):
            a, b = i1.get(uri, {}), i2.get(uri, {})
            if a.get("sha1") == b.get("sha1"):
                continue
            t = b.get("t_switch")
            t = (t + t_offset) if t is not None else walk_end
            # never before a change inside the tile has been called
            for c in changes:
                if hits(uri, c):
                    t = max(t, c["t_detect"] + t_offset)
            self.switch[uri] = t
        # a coarse tile switches once all the detail inside it has
        leaves_of = {}
        for ts in (self.v1, self.v2):
            for mid in ts["root"]["children"]:
                leaves_of.setdefault(mid["content"]["uri"], set()).update(l["content"]["uri"] for l in mid["children"])
        for mid, leaves in leaves_of.items():
            ts = [self.switch[u] for u in leaves | {mid} if u in self.switch]
            if ts:
                self.switch[mid] = max(ts)
        if self.switch:
            self.switch["root.glb"] = max(self.switch.values())
        self.changes = [dict(c, t_detect=c["t_detect"] + t_offset) for c in (self.update or {}).get("changes", [])]
        self.tile_status = []
        for mid in self.v2["root"]["children"]:
            for leaf in mid["children"]:
                u = leaf["content"]["uri"]
                inf = i2.get(u, {})
                tc = inf.get("t_confirm")
                self.tile_status.append({"uri": u, "box": leaf["boundingVolume"]["box"], "status": inf.get("status"),
                                         "t": (tc + t_offset) if tc is not None else None,
                                         "t_switch": self.switch.get(u)})

    def state(self, t: float) -> frozenset:
        """Tiles already on v2 at time t (changes whenever a tile switches)."""
        return frozenset(u for u, ts in self.switch.items() if t >= ts)

    def tileset(self, t: float) -> dict:
        on = self.state(t)
        if self.v2 is None:
            ts = copy.deepcopy(self.v1)
            self._prefix(ts["root"], self.prefix["v1"])
            return ts
        pick = lambda uri: "v2" if uri in on else "v1"  # noqa: E731
        mids1 = {m["content"]["uri"]: m for m in self.v1["root"]["children"]}
        mids2 = {m["content"]["uri"]: m for m in self.v2["root"]["children"]}
        children = []
        for uri in sorted(set(mids1) | set(mids2)):
            m1, m2 = mids1.get(uri), mids2.get(uri)
            src = (m2 if pick(uri) == "v2" else m1)
            leaves1 = {l["content"]["uri"]: l for l in (m1 or {}).get("children", [])}
            leaves2 = {l["content"]["uri"]: l for l in (m2 or {}).get("children", [])}
            leaves = []
            for lu in sorted(set(leaves1) | set(leaves2)):
                v = pick(lu)
                l = leaves2.get(lu) if v == "v2" else leaves1.get(lu)
                if l is None:
                    continue  # this tile does not exist in the version shown now
                l = copy.deepcopy(l)
                l["content"]["uri"] = self.prefix[v] + lu
                leaves.append(l)
            box = _union(m1["boundingVolume"]["box"], m2["boundingVolume"]["box"]) if m1 and m2 else \
                (m1 or m2)["boundingVolume"]["box"]
            # The two versions may come from different tilers: keep the larger error, so the viewer
            # never holds a coarse tile closer than its own detail allows.
            err = max(m["geometricError"] for m in (m1, m2) if m)
            node = {"boundingVolume": {"box": box}, "geometricError": err,
                    "refine": "REPLACE", "children": leaves}
            if src is not None:
                node["content"] = {"uri": self.prefix[pick(uri)] + uri}
            children.append(node)
        root = {"boundingVolume": {"box": _union(self.v1["root"]["boundingVolume"]["box"],
                                                  self.v2["root"]["boundingVolume"]["box"])},
                "geometricError": max(self.v1["root"]["geometricError"], self.v2["root"]["geometricError"]),
                "refine": "REPLACE",
                "content": {"uri": self.prefix[pick("root.glb")] + "root.glb"}, "children": children}
        return {"asset": self.v1["asset"], "geometricError": self.v1["geometricError"], "root": root}

    @staticmethod
    def _prefix(node, p):
        if "content" in node:
            node["content"]["uri"] = p + node["content"]["uri"]
        for c in node.get("children", []):
            LiveMap._prefix(c, p)
