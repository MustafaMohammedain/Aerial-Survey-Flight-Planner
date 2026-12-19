# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Planar geometry, analytical axis cuts, polygon dissolve, rect clipping, and corridor primitives."""

import math
from typing import Dict, List, Optional, Tuple

Point = List[float]
Ring = List[Point]
Polygon = List[Ring]
BBox = Tuple[float, float, float, float]


def ring_area(r: Ring) -> float:
    s = 0.0
    n = len(r)
    j = n - 1
    for i in range(n):
        s += r[j][0] * r[i][1] - r[i][0] * r[j][1]
        j = i
    return 0.5 * s


def poly_area(P: Polygon) -> float:
    return sum(ring_area(r) for r in P)


def multi_area(Ps: List[Polygon]) -> float:
    return sum(poly_area(P) for P in Ps)


def clean_line(r: Ring, eps: float = 1e-9) -> Ring:
    out: Ring = []
    for p in r:
        if not out or abs(p[0] - out[-1][0]) > eps or abs(p[1] - out[-1][1]) > eps:
            out.append([p[0], p[1]])
    return out


def clean_ring(r: Ring, eps: float = 1e-9) -> Ring:
    out = clean_line(r, eps)
    while len(out) > 1 and abs(out[0][0] - out[-1][0]) <= eps and abs(out[0][1] - out[-1][1]) <= eps:
        out.pop()
    return out


def normalize(P: Polygon) -> Polygon:
    """Normalize polygon: outer ring CCW, holes CW, degenerate rings dropped."""
    if not P:
        return []
    out: Polygon = []
    for i, ring in enumerate(P):
        r = clean_ring(ring)
        if len(r) < 3:
            if i == 0:
                return []
            continue
        a = ring_area(r)
        if abs(a) < 1e-12:
            if i == 0:
                return []
            continue
        if (i == 0) != (a > 0):
            r = list(reversed(r))
        out.append(r)
    return out if (out and ring_area(out[0]) > 0) else []


def bbox(P: Polygon) -> BBox:
    x0 = math.inf
    y0 = math.inf
    x1 = -math.inf
    y1 = -math.inf
    for p in P[0]:
        if p[0] < x0:
            x0 = p[0]
        if p[0] > x1:
            x1 = p[0]
        if p[1] < y0:
            y0 = p[1]
        if p[1] > y1:
            y1 = p[1]
    return (x0, y0, x1, y1)


def poly_span(P: Polygon) -> float:
    if not P or not P[0]:
        return 1.0
    b = bbox(P)
    return max(b[2] - b[0], b[3] - b[1], 1e-9)


def bbox_multi(Ps: List[Polygon]) -> BBox:
    x0 = math.inf
    y0 = math.inf
    x1 = -math.inf
    y1 = -math.inf
    for P in Ps:
        c = bbox(P)
        x0 = min(x0, c[0])
        y0 = min(y0, c[1])
        x1 = max(x1, c[2])
        y1 = max(y1, c[3])
    return (x0, y0, x1, y1)


def bb_union(a: BBox, b: BBox) -> BBox:
    return (min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3]))


def bb_touch(a: BBox, b: BBox, e: float = 1e-6) -> bool:
    return a[0] <= b[2] + e and b[0] <= a[2] + e and a[1] <= b[3] + e and b[1] <= a[3] + e


def bb_area(b: BBox) -> float:
    return (b[2] - b[0]) * (b[3] - b[1])


def max_dim(b: BBox) -> float:
    return max(b[2] - b[0], b[3] - b[1])


def in_ring(pt: Point, r: Ring) -> bool:
    x, y = pt[0], pt[1]
    c = False
    n = len(r)
    j = n - 1
    for i in range(n):
        xi, yi = r[i][0], r[i][1]
        xj, yj = r[j][0], r[j][1]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def in_poly(pt: Point, P: Polygon) -> bool:
    if not P or not in_ring(pt, P[0]):
        return False
    for r in P[1:]:
        if in_ring(pt, r):
            return False
    return True


def seg_dist2(p: Point, a: Point, b: Point) -> float:
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    L = dx * dx + dy * dy
    t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L if L else 0.0
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    x = a[0] + t * dx - p[0]
    y = a[1] + t * dy - p[1]
    return x * x + y * y


def boundary_dist(p: Point, P: Polygon) -> float:
    d = math.inf
    for r in P:
        n = len(r)
        j = n - 1
        for i in range(n):
            q = seg_dist2(p, r[j], r[i])
            if q < d:
                d = q
            j = i
    return math.sqrt(d)


def sdist(p: Point, P: Polygon) -> float:
    d = boundary_dist(p, P)
    return d if in_poly(p, P) else -d


def rotate_poly(P: Polygon, ang: float) -> Polygon:
    c = math.cos(ang)
    s = math.sin(ang)
    return [[[p[0] * c + p[1] * s, -p[0] * s + p[1] * c] for p in r] for r in P]


def unrotate_pt(p: Point, ang: float) -> Point:
    c = math.cos(ang)
    s = math.sin(ang)
    return [p[0] * c - p[1] * s, p[0] * s + p[1] * c]


def unrotate_poly(P: Polygon, ang: float) -> Polygon:
    c = math.cos(ang)
    s = math.sin(ang)
    return [[[p[0] * c - p[1] * s, p[0] * s + p[1] * c] for p in r] for r in P]


def centroid(P: Polygon) -> Point:
    A = 0.0
    cx = 0.0
    cy = 0.0
    for r in P:
        n = len(r)
        j = n - 1
        for i in range(n):
            f = r[j][0] * r[i][1] - r[i][0] * r[j][1]
            A += f
            cx += (r[j][0] + r[i][0]) * f
            cy += (r[j][1] + r[i][1]) * f
            j = i
    return [cx / (3.0 * A), cy / (3.0 * A)] if abs(A) > 1e-18 else P[0][0][:]


def interior_point(P: Polygon) -> Point:
    b = bbox(P)
    span_y = b[3] - b[1]
    eps = max(1e-11, span_y * 1e-9)
    best: Optional[Point] = None
    best_len = -1.0
    for f in (0.5, 0.3, 0.7, 0.15, 0.85, 0.4, 0.6):
        y = b[1] + span_y * f + eps
        xs: List[float] = []
        for r in P:
            n = len(r)
            j = n - 1
            for i in range(n):
                a, c = r[j], r[i]
                if (a[1] > y) != (c[1] > y):
                    xs.append(a[0] + (y - a[1]) * (c[0] - a[0]) / (c[1] - a[1]))
                j = i
        xs.sort()
        for k in range(0, len(xs) - 1, 2):
            ln = xs[k + 1] - xs[k]
            if ln > best_len:
                best_len = ln
                best = [0.5 * (xs[k] + xs[k + 1]), y]
    return best if best is not None else centroid(P)


def hull(pts: List[Point]) -> Ring:
    sorted_pts = sorted(pts, key=lambda pt: (pt[0], pt[1]))
    p: Ring = []
    for q in sorted_pts:
        if not p or q[0] != p[-1][0] or q[1] != p[-1][1]:
            p.append([q[0], q[1]])
    if len(p) < 3:
        return p
    lo: Ring = []
    for q in p:
        while len(lo) >= 2 and ((lo[-1][0] - lo[-2][0]) * (q[1] - lo[-2][1]) - (lo[-1][1] - lo[-2][1]) * (q[0] - lo[-2][0])) <= 0:
            lo.pop()
        lo.append(q)
    hi: Ring = []
    for q in reversed(p):
        while len(hi) >= 2 and ((hi[-1][0] - hi[-2][0]) * (q[1] - hi[-2][1]) - (hi[-1][1] - hi[-2][1]) * (q[0] - hi[-2][0])) <= 0:
            hi.pop()
        hi.append(q)
    lo.pop()
    hi.pop()
    return lo + hi


def min_rect(P: Polygon) -> Dict[str, float]:
    h = hull(P[0])
    best = None
    nh = len(h)
    for i in range(nh):
        a = h[i]
        b = h[(i + 1) % nh]
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        c = math.cos(ang)
        s = math.sin(ang)
        u0 = math.inf
        u1 = -math.inf
        v0 = math.inf
        v1 = -math.inf
        for p in h:
            u = p[0] * c + p[1] * s
            v = -p[0] * s + p[1] * c
            if u < u0:
                u0 = u
            if u > u1:
                u1 = u
            if v < v0:
                v0 = v
            if v > v1:
                v1 = v
        area = (u1 - u0) * (v1 - v0)
        if best is None or area < best["area"] - 1e-12 * max(1.0, area):
            best = {"ang": ang % math.pi, "w": u1 - u0, "h": v1 - v0, "area": area}
    return best if best is not None else {"ang": 0.0, "w": 0.0, "h": 0.0, "area": 0.0}


def extent_at(P: Polygon, ang: float) -> Tuple[float, float]:
    c = math.cos(ang)
    s = math.sin(ang)
    u0 = math.inf
    u1 = -math.inf
    v0 = math.inf
    v1 = -math.inf
    for p in P[0]:
        u = p[0] * c + p[1] * s
        v = -p[0] * s + p[1] * c
        if u < u0:
            u0 = u
        if u > u1:
            u1 = u
        if v < v0:
            v0 = v
        if v > v1:
            v1 = v
    return (u1 - u0, v1 - v0)


def nudge(P: Polygon, axis: int, c: float) -> float:
    eps = max(1e-9, poly_span(P) * 1e-10)
    step = 2.5 * eps
    for _ in range(24):
        hit = False
        for r in P:
            for p in r:
                if abs(p[axis] - c) < eps:
                    hit = True
                    break
            if hit:
                break
        if not hit:
            return c
        c += step
    return c


def interior_ring_point(r: Ring) -> Point:
    return interior_point([r if ring_area(r) > 0 else list(reversed(r))])


def assemble(outers: List[Ring], holes: List[Ring]) -> List[Polygon]:
    polys = [[r] for r in outers]
    if len(polys) == 1:
        for h in holes:
            polys[0].append(h)
        return polys
    for h in holes:
        t = interior_ring_point(h)
        owner = next((P for P in polys if in_ring(t, P[0])), None) or next((P for P in polys if in_ring(h[0], P[0])), None)
        if owner is not None:
            owner.append(h)
    return polys


def split_axis(P: Polygon, axis: int, c: float) -> Dict[str, object]:
    span = poly_span(P)
    area_eps = max(1e-12, span * span * 1e-14)
    c = nudge(P, axis, c)
    o = 1 - axis
    whole: List[List[Tuple[Ring, bool]]] = [[], []]
    chains: List[List[dict]] = [[], []]
    for ri, r in enumerate(P):
        n = len(r)
        side = [1 if pt[axis] > c else 0 for pt in r]
        n_hi = sum(side)
        if n_hi == 0:
            whole[0].append((r, ri > 0))
            continue
        if n_hi == n:
            whole[1].append((r, ri > 0))
            continue
        X: List[Optional[Point]] = [None] * n
        for i in range(n):
            j = (i + 1) % n
            if side[i] != side[j]:
                a, b = r[i], r[j]
                t = (c - a[axis]) / (b[axis] - a[axis])
                q = [0.0, 0.0]
                q[axis] = c
                q[o] = a[o] + t * (b[o] - a[o])
                X[i] = q
        s = 0
        while side[s] == side[(s + 1) % n]:
            s += 1
        cur = {"pts": [X[s]], "s": X[s], "side": side[(s + 1) % n]}
        for k in range(1, n + 1):
            i = (s + k) % n
            cur["pts"].append(r[i])
            if X[i] is not None:
                cur["pts"].append(X[i])
                cur["e"] = X[i]
                chains[cur["side"]].append(cur)
                if k < n:
                    cur = {"pts": [X[i]], "s": X[i], "side": side[(i + 1) % n]}

    out_sides: List[List[Polygon]] = []
    for sd in (0, 1):
        direction = (1 if sd == 0 else -1) if axis == 0 else (-1 if sd == 0 else 1)
        ch = chains[sd]
        outers: List[Ring] = []
        holes: List[Ring] = []
        for w_ring, is_hole in whole[sd]:
            (holes if is_hole else outers).append(w_ring)
        if ch:
            ev = []
            for k, q in enumerate(ch):
                ev.append((direction * q["e"][o], 0, k, True))
                ev.append((direction * q["s"][o], 1, k, False))
            ev.sort(key=lambda x: (x[0], x[1]))
            nxt = [-1] * len(ch)
            ok = True
            for i in range(0, len(ev), 2):
                if not ev[i][3] or ev[i + 1][3]:
                    ok = False
                    break
                nxt[ev[i][2]] = ev[i + 1][2]
            if not ok:
                nxt = [-1] * len(ch)
                starts = [e for e in ev if not e[3]]
                used = set()
                for e in ev:
                    if not e[3]:
                        continue
                    best = None
                    for st in starts:
                        if st[2] not in used and st[0] >= e[0] and (best is None or st[0] < best[0]):
                            best = st
                    if best is None:
                        for st in starts:
                            if st[2] not in used and (best is None or st[0] < best[0]):
                                best = st
                    if best is not None:
                        used.add(best[2])
                        nxt[e[2]] = best[2]
            seen = [False] * len(ch)
            for k0 in range(len(ch)):
                if seen[k0]:
                    continue
                ring: Ring = []
                k = k0
                guard = 0
                while k >= 0 and not seen[k] and guard <= len(ch):
                    guard += 1
                    seen[k] = True
                    ring.extend(ch[k]["pts"])
                    k = nxt[k]
                rr = clean_ring(ring, 0.0)
                if len(rr) >= 3:
                    a = ring_area(rr)
                    if a > area_eps:
                        outers.append(rr)
                    elif a < -area_eps:
                        holes.append(rr)
        out_sides.append(assemble(outers, holes))
    return {"lo": out_sides[0], "hi": out_sides[1], "c": c}


def area_below(P: Polygon, axis: int, t: float) -> float:
    s = 0.0
    if axis == 0:
        for r in P:
            n = len(r)
            if n < 3:
                continue
            ax, ay = r[-1][0], r[-1][1]
            for p in r:
                bx, by = p[0], p[1]
                ea = ax < t
                eb = bx < t
                if ea:
                    if eb:
                        s -= 0.5 * (ay + by) * (bx - ax)
                    else:
                        my = ay + (t - ax) * (by - ay) / (bx - ax)
                        s -= 0.5 * (ay + my) * (t - ax)
                elif eb:
                    my = ay + (t - ax) * (by - ay) / (bx - ax)
                    s -= 0.5 * (my + by) * (bx - t)
                ax, ay = bx, by
    else:
        for r in P:
            n = len(r)
            if n < 3:
                continue
            ax, ay = r[-1][0], r[-1][1]
            for p in r:
                bx, by = p[0], p[1]
                ea = ay < t
                eb = by < t
                if ea:
                    if eb:
                        s += 0.5 * (ax + bx) * (by - ay)
                    else:
                        mx = ax + (t - ay) * (bx - ax) / (by - ay)
                        s += 0.5 * (ax + mx) * (t - ay)
                elif eb:
                    mx = ax + (t - ay) * (bx - ax) / (by - ay)
                    s += 0.5 * (mx + bx) * (by - t)
                ax, ay = bx, by
    return s


def cut_at_area(P: Polygon, axis: int, target: float, lo: float, hi: float) -> float:
    span = abs(hi - lo)
    if span <= 0.0:
        return lo
    tol = max(1e-11, span * 1e-12)
    area_tol = max(1e-12, abs(target) * 1e-11)
    base_area = 0.0
    active: List[Tuple[float, float, float, float]] = []
    if axis == 0:
        for r in P:
            if len(r) < 3:
                continue
            ax, ay = r[-1][0], r[-1][1]
            for p in r:
                bx, by = p[0], p[1]
                if ax <= lo and bx <= lo:
                    base_area -= 0.5 * (ay + by) * (bx - ax)
                elif ax < hi or bx < hi:
                    active.append((ax, ay, bx, by))
                ax, ay = bx, by
    else:
        for r in P:
            if len(r) < 3:
                continue
            ax, ay = r[-1][0], r[-1][1]
            for p in r:
                bx, by = p[0], p[1]
                if ay <= lo and by <= lo:
                    base_area += 0.5 * (ax + bx) * (by - ay)
                elif ay < hi or by < hi:
                    active.append((ax, ay, bx, by))
                ax, ay = bx, by

    def eval_area(t: float) -> float:
        s = base_area
        if axis == 0:
            for ax, ay, bx, by in active:
                ea = ax < t
                eb = bx < t
                if ea:
                    if eb:
                        s -= 0.5 * (ay + by) * (bx - ax)
                    else:
                        my = ay + (t - ax) * (by - ay) / (bx - ax)
                        s -= 0.5 * (ay + my) * (t - ax)
                elif eb:
                    my = ay + (t - ax) * (by - ay) / (bx - ax)
                    s -= 0.5 * (my + by) * (bx - t)
        else:
            for ax, ay, bx, by in active:
                ea = ay < t
                eb = by < t
                if ea:
                    if eb:
                        s += 0.5 * (ax + bx) * (by - ay)
                    else:
                        mx = ax + (t - ay) * (bx - ax) / (by - ay)
                        s += 0.5 * (ax + mx) * (t - ay)
                elif eb:
                    mx = ax + (t - ay) * (bx - ax) / (by - ay)
                    s += 0.5 * (mx + bx) * (by - t)
        return s

    f_lo = eval_area(lo) - target
    if f_lo >= 0.0:
        return lo
    f_hi = eval_area(hi) - target
    if f_hi <= 0.0:
        return hi
    for it in range(56):
        width = hi - lo
        if width <= tol:
            break
        if it % 3 != 2 and f_hi > f_lo:
            st = lo + width * (-f_lo) / (f_hi - f_lo)
            margin = 0.05 * width
            mid = st if (lo + margin < st < hi - margin) else 0.5 * (lo + hi)
        else:
            mid = 0.5 * (lo + hi)
        f_mid = eval_area(mid) - target
        if abs(f_mid) <= area_tol:
            return mid
        if f_mid < 0.0:
            lo, f_lo = mid, f_mid
        else:
            hi, f_hi = mid, f_mid
        if it in (4, 10, 18) and len(active) > 16:
            nxt: List[Tuple[float, float, float, float]] = []
            if axis == 0:
                for e in active:
                    ax, ay, bx, by = e
                    if ax <= lo and bx <= lo:
                        base_area -= 0.5 * (ay + by) * (bx - ax)
                    elif ax < hi or bx < hi:
                        nxt.append(e)
            else:
                for e in active:
                    ax, ay, bx, by = e
                    if ay <= lo and by <= lo:
                        base_area += 0.5 * (ax + bx) * (by - ay)
                    elif ay < hi or by < hi:
                        nxt.append(e)
            active = nxt
    return 0.5 * (lo + hi)


def simplify_ring(r: Ring) -> Ring:
    pts = clean_ring(r, 0.0)
    changed = True
    while changed and len(pts) > 3:
        changed = False
        out: Ring = []
        n = len(pts)
        for i in range(n):
            a = pts[(i + n - 1) % n]
            b = pts[i]
            c = pts[(i + 1) % n]
            axis_run = (a[0] == b[0] == c[0]) or (a[1] == b[1] == c[1])
            cr = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
            ln = math.hypot(c[0] - a[0], c[1] - a[1])
            spike = abs(cr) < 1e-9 * max(1.0, ln) and ((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])) < 0
            if axis_run or spike or abs(cr) < 1e-12 * max(1.0, ln * ln):
                changed = True
                continue
            out.append(b)
        pts = out
    return pts


def chain_edges(edges: List[Tuple[Point, Point]]) -> List[Polygon]:
    out_map: Dict[Tuple[float, float], List[int]] = {}
    for i, e in enumerate(edges):
        out_map.setdefault((e[0][0], e[0][1]), []).append(i)
    used = [False] * len(edges)
    rings: List[Ring] = []
    for i0 in range(len(edges)):
        if used[i0]:
            continue
        start_key = (edges[i0][0][0], edges[i0][0][1])
        ring: Ring = [edges[i0][0]]
        cur = i0
        used[cur] = True
        for _ in range(len(edges) + 1):
            p = edges[cur][1]
            k = (p[0], p[1])
            if k == start_key:
                break
            ring.append(p)
            cand = [j for j in out_map.get(k, ()) if not used[j]]
            if not cand:
                break
            nx = cand[0]
            if len(cand) > 1:
                a = edges[cur][0]
                dx, dy = p[0] - a[0], p[1] - a[1]
                best = -math.inf
                for j in cand:
                    q = edges[j][1]
                    turn = math.atan2(dx * (q[1] - p[1]) - dy * (q[0] - p[0]),
                                      dx * (q[0] - p[0]) + dy * (q[1] - p[1]))
                    if turn > best:
                        best = turn
                        nx = j
            cur = nx
            used[cur] = True
        r = simplify_ring(ring)
        if len(r) >= 3:
            rings.append(r)
    outers: List[Ring] = []
    holes: List[Ring] = []
    for r in rings:
        a = ring_area(r)
        if a > 1e-9:
            outers.append(r)
        elif a < -1e-9:
            holes.append(r)
    return assemble(outers, holes)


def dissolve(polys: List[Polygon]) -> List[Polygon]:
    H: Dict[float, List[Tuple[float, float]]] = {}
    V: Dict[float, List[Tuple[float, float]]] = {}
    edges: List[Tuple[Point, Point]] = []
    for P in polys:
        for r in P:
            n = len(r)
            for i in range(n):
                a, b = r[i], r[(i + 1) % n]
                if a[1] == b[1]:
                    H.setdefault(a[1], []).append((a[0], b[0]))
                elif a[0] == b[0]:
                    V.setdefault(a[0], []).append((a[1], b[1]))
                else:
                    edges.append((a, b))

    for is_h, mp in ((True, H), (False, V)):
        for c, L in mp.items():
            if len(L) == 1:
                s, e = L[0]
                edges.append(([s, c], [e, c]) if is_h else ([c, s], [c, e]))
                continue
            ts = sorted({t for seg in L for t in seg})
            for k in range(len(ts) - 1):
                t0, t1 = ts[k], ts[k + 1]
                net = 0
                for s, e in L:
                    if s < e:
                        if s <= t0 and e >= t1:
                            net += 1
                    elif e <= t0 and s >= t1:
                        net -= 1
                if net > 0:
                    edges.append(([t0, c], [t1, c]) if is_h else ([c, t0], [c, t1]))
                elif net < 0:
                    edges.append(([t1, c], [t0, c]) if is_h else ([c, t1], [c, t0]))
    return chain_edges(edges)


def merge_intervals(iv: List[List[float]]) -> List[List[float]]:
    iv.sort(key=lambda x: x[0])
    out: List[List[float]] = []
    for a, b in iv:
        if out and a <= out[-1][1]:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return out


def clip_to_rects(P: Polygon, rects: List[List[float]]) -> List[Polygon]:
    vs = sorted({v for r in rects for v in (r[2], r[3])})
    b = bbox(P)
    rest = [P]
    pieces: List[Polygon] = []
    for i, v in enumerate(vs):
        if v <= b[1]:
            continue
        lo: List[Polygon] = []
        hi: List[Polygon] = []
        for Q in rest:
            if bbox(Q)[3] <= v:
                lo.append(Q)
                continue
            s = split_axis(Q, 1, v)
            lo.extend(s["lo"])
            hi.extend(s["hi"])
        rest = hi
        if i > 0:
            va, vb = vs[i - 1], v
            iv = merge_intervals([[r[0], r[1]] for r in rects if r[2] <= va and r[3] >= vb])
            for Q in lo:
                for ua, ub in iv:
                    parts = [Q]
                    qb = bbox(Q)
                    if ua > qb[0]:
                        parts = [x for X in parts for x in split_axis(X, 0, ua)["hi"]]
                    if ub < qb[2]:
                        parts = [x for X in parts for x in split_axis(X, 0, ub)["lo"]]
                    pieces.extend(parts)
        if not rest:
            break
    return dissolve(pieces) if pieces else []


def snap_vertices(polys: List[Polygon], ref_points: List[Point], tol: float) -> List[Polygon]:
    if tol <= 0.0:
        return polys
    cell = tol * 4.0
    tol2 = tol * tol
    grid: Dict[Tuple[int, int], List[Point]] = {}

    def find(p: Point) -> Optional[Point]:
        kx = math.floor(p[0] / cell)
        ky = math.floor(p[1] / cell)
        best = None
        bd = tol2
        for ix in range(kx - 1, kx + 2):
            for iy in range(ky - 1, ky + 2):
                for q in grid.get((ix, iy), ()):
                    d = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2
                    if d <= bd:
                        bd = d
                        best = q
        return best

    def register(p: Point) -> Point:
        q = find(p)
        if q is not None:
            return q
        key = (math.floor(p[0] / cell), math.floor(p[1] / cell))
        grid.setdefault(key, []).append(p)
        return p

    for p in ref_points:
        register(p)

    out_polys: List[Polygon] = []
    for poly in polys:
        np_rings: Polygon = []
        fallback = False
        for ri, ring in enumerate(poly):
            nr = clean_ring([register(p) for p in ring], 0.0)
            if len(nr) < 3 or ring_area(nr) == 0.0:
                if ri == 0:
                    fallback = True
                    break
                continue
            np_rings.append(nr)
        out_polys.append(poly if (fallback or not np_rings) else np_rings)
    return out_polys


def shared_length(A: Polygon, B: Polygon) -> float:
    def lines(P: Polygon) -> Dict[Tuple[str, float], List[Tuple[float, float]]]:
        m: Dict[Tuple[str, float], List[Tuple[float, float]]] = {}
        for r in P:
            n = len(r)
            for i in range(n):
                a, b = r[i], r[(i + 1) % n]
                if a[1] == b[1]:
                    m.setdefault(("h", a[1]), []).append((a[0], b[0]))
                elif a[0] == b[0]:
                    m.setdefault(("v", a[0]), []).append((a[1], b[1]))
        return m

    la, lb = lines(A), lines(B)
    tot = 0.0
    for k, LA in la.items():
        LB = lb.get(k)
        if not LB:
            continue
        for s1, e1 in LA:
            for s2, e2 in LB:
                if (s1 < e1) == (s2 < e2):
                    continue
                ov = min(max(s1, e1), max(s2, e2)) - max(min(s1, e1), min(s2, e2))
                if ov > 0.0:
                    tot += ov
    return tot


# ---- Corridor / polyline primitives ------------------------------------------------------------
def line_length(L: Ring) -> float:
    return sum(math.hypot(L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1]) for i in range(1, len(L)))


def sub_line(L: Ring, s0: float, s1: float) -> Optional[Ring]:
    out: Ring = []
    acc = 0.0
    for i in range(1, len(L)):
        a, b = L[i - 1], L[i]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d == 0.0:
            continue
        e0, e1 = acc, acc + d
        if e1 >= s0 and e0 <= s1:
            if not out:
                t = max(0.0, (s0 - e0) / d)
                out.append([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])
            if e1 <= s1:
                out.append(b[:])
            else:
                t = (s1 - e0) / d
                out.append([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])
                break
        acc = e1
    return out if len(clean_line(out, 1e-9)) >= 2 else None


def point_at(L: Ring, s: float) -> Tuple[Point, Point]:
    acc = 0.0
    for i in range(1, len(L)):
        a, b = L[i - 1], L[i]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if acc + d >= s and d > 0.0:
            t = (s - acc) / d
            return ([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t],
                    [(b[0] - a[0]) / d, (b[1] - a[1]) / d])
        acc += d
    a, b = L[-2], L[-1]
    d = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
    return (b[:], [(b[0] - a[0]) / d, (b[1] - a[1]) / d])


def seg_x(a: Point, b: Point, c: Point, d: Point) -> Optional[Point]:
    r = (b[0] - a[0], b[1] - a[1])
    s = (d[0] - c[0], d[1] - c[1])
    den = r[0] * s[1] - r[1] * s[0]
    if abs(den) < 1e-12:
        return None
    t = ((c[0] - a[0]) * s[1] - (c[1] - a[1]) * s[0]) / den
    u = ((c[0] - a[0]) * r[1] - (c[1] - a[1]) * r[0]) / den
    if 1e-9 < t < 1.0 - 1e-9 and 1e-9 < u < 1.0 - 1e-9:
        return [a[0] + t * r[0], a[1] + t * r[1]]
    return None


def uncross(pl: Ring) -> Ring:
    pts = [p[:] for p in pl]
    for _ in range(50):
        hit = None
        for i in range(len(pts) - 1):
            for j in range(i + 2, len(pts) - 1):
                x = seg_x(pts[i], pts[i + 1], pts[j], pts[j + 1])
                if x is not None:
                    hit = (i, j, x)
                    break
            if hit is not None:
                break
        if hit is None:
            break
        i, j, x = hit
        pts = pts[: i + 1] + [x] + pts[j + 1:]
    return pts


def buffer_line(L: Ring, h: float, e0: float, e1: float) -> Optional[Polygon]:
    L = clean_line(L, 1e-9)
    if len(L) < 2:
        return None
    n = len(L)
    dirs = []
    for i in range(1, n):
        d = math.hypot(L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1])
        dirs.append(((L[i][0] - L[i - 1][0]) / d, (L[i][1] - L[i - 1][1]) / d))
    P0 = [L[0][0] - dirs[0][0] * e0, L[0][1] - dirs[0][1] * e0]
    dl = dirs[-1]
    Pn = [L[-1][0] + dl[0] * e1, L[-1][1] + dl[1] * e1]
    pts = [P0] + L[1:n - 1] + [Pn]

    def side(sgn: float) -> Ring:
        out: Ring = []
        for i, p in enumerate(pts):
            if i == 0 or i == n - 1:
                d = dirs[0 if i == 0 else n - 2]
                out.append([p[0] - d[1] * sgn * h, p[1] + d[0] * sgn * h])
                continue
            d0 = dirs[i - 1]
            d1 = dirs[i]
            ax, ay = -d0[1] * sgn, d0[0] * sgn
            bx, by = -d1[1] * sgn, d1[0] * sgn
            bisx, bisy = ax + bx, ay + by
            lb = math.hypot(bisx, bisy)
            cos_half = lb / 2.0
            if cos_half > 0.35:
                out.append([p[0] + bisx / lb * h / cos_half, p[1] + bisy / lb * h / cos_half])
            else:
                out.append([p[0] + ax * h, p[1] + ay * h])
                out.append([p[0] + bx * h, p[1] + by * h])
        return out

    left = uncross(side(1.0))
    right = uncross(side(-1.0))
    r = clean_ring(right + list(reversed(left)), 1e-9)
    return [r] if ring_area(r) > 0 else [list(reversed(r))]


def offset_line(L: Ring, d: float) -> Ring:
    n = len(L)
    out: Ring = []

    def nrm(i: int) -> Tuple[float, float]:
        a, b = L[i], L[i + 1]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
        return (-(b[1] - a[1]) / seg_len, (b[0] - a[0]) / seg_len)

    for i in range(n):
        n0 = nrm(i - 1) if i > 0 else nrm(0)
        n1 = nrm(i) if i < n - 1 else nrm(n - 2)
        mx = n0[0] + n1[0]
        my = n0[1] + n1[1]
        ml = math.hypot(mx, my) or 1.0
        mx /= ml
        my /= ml
        k = max(0.3, mx * n1[0] + my * n1[1])
        out.append([L[i][0] + mx * d / k, L[i][1] + my * d / k])
    return out
