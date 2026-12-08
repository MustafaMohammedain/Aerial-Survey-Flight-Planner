# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Pure-Python map colours shared by the QGIS layers and the Web UI.

Mirrors ``PALETTE`` / ``COL`` and the ``colour()`` graph-colouring helper in
``flightplanner/web/app.js`` so blocks, GCPs, QC points and D-RTK bases look the
same in QGIS as in the standalone app.
"""

import math

PALETTE = (
    "#4fb39a",
    "#e5a23a",
    "#7e8cf2",
    "#e5687a",
    "#59b7e8",
    "#b88cf0",
    "#9ccf5a",
    "#f08a4b",
)

POINT_COLORS = {
    "gcp": "#f04747",
    "qc": "#1fb3e0",
    "base": "#f5b82e",
}

_BBOX_EPS = 2e-5


def _ring_bbox(ring):
    xs = [p[0] for p in ring]
    ys = [p[1] for p in ring]
    return min(xs), min(ys), max(xs), max(ys)


def block_colors(segments):
    """Return one palette colour per segment so touching/overlapping blocks differ.

    Same greedy algorithm as ``colour()`` in app.js: neighbours are segments whose
    flight-polygon bounding boxes touch, the most-connected segments are coloured
    first, and among the free colours the least-used one is picked.
    """
    n = len(segments)
    if n == 0:
        return []
    bbs = []
    for s in segments:
        fly = s.get("fly") or []
        bbs.append(_ring_bbox(fly[0]) if fly and fly[0] else (math.inf, math.inf, -math.inf, -math.inf))

    nb = [[] for _ in range(n)]
    for i in range(n):
        a = bbs[i]
        for j in range(i + 1, n):
            b = bbs[j]
            if a[0] - _BBOX_EPS > b[2] or b[0] - _BBOX_EPS > a[2] or a[1] - _BBOX_EPS > b[3] or b[1] - _BBOX_EPS > a[3]:
                continue
            nb[i].append(j)
            nb[j].append(i)

    use = [0] * len(PALETTE)
    col = [-1] * n
    for i in sorted(range(n), key=lambda k: (-len(nb[k]), k)):
        taken = {col[j] for j in nb[i] if col[j] >= 0}
        best = -1
        for c in range(len(PALETTE)):
            if c not in taken and (best < 0 or use[c] < use[best]):
                best = c
        if best < 0:
            best = use.index(min(use))
        col[i] = best
        use[best] += 1
    return [PALETTE[c] for c in col]


def segment_colors(segments):
    """Keep colours already chosen by the Web UI (``s['color']``); otherwise compute them."""
    if segments and all(isinstance(s.get("color"), str) and s["color"].startswith("#") for s in segments):
        return [s["color"] for s in segments]
    return block_colors(segments)


def range_circle(lon, lat, radius_m, vertices=72):
    """Closed WGS 84 ring approximating a ground circle of ``radius_m`` around lon/lat."""
    from .geodesy import local_frame

    fr = local_frame(lon, lat)
    ring = []
    for k in range(vertices):
        t = 2.0 * math.pi * k / vertices
        ring.append(list(fr.inv(radius_m * math.cos(t), radius_m * math.sin(t))))
    ring.append(ring[0])
    return ring
