# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Pure-Python aerial survey planning engine (ported from Flight Planner engine.js).

Includes equal-area 2D segmentation, concave bend zones, strip balancing, vertex snapping,
automated GCP/QC framing (with shape-dependent center anchor & auto spacing), linear corridor
planning, Welzl MEC D-RTK base siting, and flight-line estimation.
"""

import math
from typing import Any, Callable, Dict, List, Optional, Tuple

from .geodesy import local_frame
from .geometry import (
    Polygon,
    Ring,
    Point,
    area_below,
    bb_area,
    bb_touch,
    bb_union,
    bbox,
    boundary_dist,
    buffer_line,
    centroid,
    clean_line,
    clean_ring,
    clip_to_rects,
    cut_at_area,
    dissolve,
    extent_at,
    hull,
    in_poly,
    in_ring,
    interior_point,
    line_length,
    max_dim,
    min_rect,
    normalize,
    offset_line,
    point_at,
    poly_area,
    poly_span,
    ring_area,
    rotate_poly,
    seg_dist2,
    seg_x,
    shared_length,
    snap_vertices,
    split_axis,
    sub_line,
    unrotate_poly,
    unrotate_pt,
)

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
ALIGN = 0.3
OPEN_SIDE = 0.6
CENTER_ANCHOR_MAX_ASPECT = 2.5


class CancelledError(Exception):
    """Raised when cooperative cancellation is requested."""


def _round_js(x: float) -> int:
    return int(math.floor(x + 0.5))


class _Rng:
    """Deterministic Park-Miller LCG matching engine.js."""

    def __init__(self, seed: int = 1):
        self.seed = seed

    def next(self) -> float:
        self.seed = (self.seed * 16807) % 2147483647
        return (self.seed - 1) / 2147483646.0


# ================================================================================================
# Segmentation
# ================================================================================================
COUNT = {
    "min": lambda x: max(1, int(math.floor(x + 1e-9))),
    "target": lambda x: max(1, _round_js(x)),
    "max": lambda x: max(1, int(math.ceil(x - 1e-9))),
}


def small_limit(o: dict) -> float:
    return o["T"] * 0.999 if o["mode"] == "min" else o["offcut"] * o["T"]


def big_limit(o: dict) -> float:
    if o["mode"] == "max":
        return o["T"] * 1.0005
    if o["mode"] == "target":
        return o["T"] * 1.5
    return math.inf


def mk_piece(poly: Polygon, strip: int, rects: Optional[List[List[float]]] = None) -> dict:
    bb = bbox(poly)
    return {
        "poly": poly,
        "area": poly_area(poly),
        "bb": bb,
        "rects": rects if rects is not None else [[bb[0], bb[2], bb[1], bb[3]]],
        "strip": strip,
        "len": None,
    }


def cell_plan(C: Polygon, o: dict, n_cells: Optional[int]) -> dict:
    a = poly_area(C)
    cb = bbox(C)
    U = cb[2] - cb[0]
    if n_cells == 0 and U <= o["maxLen"] * 1.0001:
        return {"C": C, "a": a, "cb": cb, "cuts": [], "offcut": True}
    if n_cells is not None:
        n = max(1, n_cells, int(math.ceil(U / o["maxLen"] - 1e-9)))
    else:
        n = max(COUNT[o["mode"]](a / o["T"]), int(math.ceil(U / o["maxLen"] - 1e-9)))
    cuts: List[float] = []
    for _ in range(8):
        cuts = []
        lo_u = cb[0]
        for j in range(1, n):
            lo_u = cut_at_area(C, 0, a * j / n, lo_u, cb[2])
            cuts.append(lo_u)
        bd = [cb[0], *cuts, cb[2]]
        if not any(bd[j + 1] - bd[j] > o["maxLen"] * 1.0001 for j in range(n)):
            break
        n += 1
    return {"C": C, "a": a, "cb": cb, "cuts": cuts}


def cut_cells(cp: dict, si: int, out: List[dict]) -> None:
    rem = [cp["C"]]
    for t in cp["cuts"]:
        hi = []
        for Q in rem:
            s = split_axis(Q, 0, t)
            for L in s["lo"]:
                out.append(mk_piece(L, si))
            hi.extend(s["hi"])
        rem = hi
    for Q in rem:
        out.append(mk_piece(Q, si))


def align_cuts(strips: List[List[dict]], bounds: List[float], o: dict, D: float) -> int:
    TOL = 0.25
    cps: List[dict] = []
    span_ref = 0.0
    for si, row in enumerate(strips):
        for cp in row:
            if not cp["cuts"]:
                continue
            span_ref = max(span_ref, cp["cb"][2] - cp["cb"][0], cp["cb"][3] - cp["cb"][1])
            ideal = cp["a"] / (len(cp["cuts"]) + 1)
            lo = ideal * (1.0 - TOL)
            hi = ideal * (1.0 + TOL)
            if o["mode"] == "min":
                lo = max(lo, min(o["T"] * 0.999, ideal * 0.999))
            if o["mode"] == "max":
                hi = min(hi, max(o["T"] * 1.0005, ideal * 1.001))
            cp["si"] = si
            cp["lim"] = (lo, hi)
            cp["ideal"] = ideal
            cp["pin"] = [None] * len(cp["cuts"])
            cps.append(cp)
    if not cps:
        return 0
    min_w = max(1e-6, span_ref * 1e-4)
    e = min_w
    cuts: List[dict] = []
    by_strip: Dict[int, List[dict]] = {}
    for cp in cps:
        for k in range(len(cp["cuts"])):
            c = {"cp": cp, "k": k, "id": len(cuts)}
            cuts.append(c)
            by_strip.setdefault(cp["si"], []).append(c)
    cl = [[i] for i in range(len(cuts))]
    of = list(range(len(cuts)))

    def u_of(c):
        return c["cp"]["cuts"][c["k"]]

    def layout_of(cp: dict, pin: List[Optional[float]]) -> Optional[List[float]]:
        n = len(cp["cuts"])
        out = cp["cuts"][:]
        k0 = -1
        u_l = cp["cb"][0]
        a_l = 0.0
        for k in range(n + 1):
            if k < n and pin[k] is None:
                continue
            u_r = pin[k] if k < n else cp["cb"][2]
            a_r = area_below(cp["C"], 0, u_r) if k < n else cp["a"]
            if u_r <= u_l + min_w:
                return None
            lo_u = u_l
            for j in range(k0 + 1, k):
                lo_u = cut_at_area(cp["C"], 0, a_l + (a_r - a_l) * (j - k0) / (k - k0), lo_u, u_r)
                out[j] = lo_u
            if k < n:
                out[k] = u_r
            k0, u_l, a_l = k, u_r, a_r
        return out

    def badness(cp: dict, cs: List[float]) -> float:
        bd = [cp["cb"][0], *cs, cp["cb"][2]]
        prev = 0.0
        worst = 0.0
        for j in range(len(bd) - 1):
            w_seg = bd[j + 1] - bd[j]
            if w_seg <= min_w or w_seg > o["maxLen"] * 1.0001:
                return math.inf
            cum = area_below(cp["C"], 0, bd[j + 1]) if j + 1 < len(bd) - 1 else cp["a"]
            x = cum - prev
            prev = cum
            if x < cp["lim"][0] or x > cp["lim"][1]:
                return math.inf
            worst = max(worst, abs(x - cp["ideal"]) / cp["ideal"])
        return worst

    def ends(a: dict, b: dict, v_b: float) -> bool:
        ua, ub = u_of(a), u_of(b)
        if abs(ua - ub) >= D:
            return False
        lo, hi = a["cp"]["C"], b["cp"]["C"]
        for x in (ua, ub, 0.5 * (ua + ub)):
            if not in_poly([x, v_b - e], lo) or not in_poly([x, v_b + e], hi):
                return False
        return True

    blocked = set()
    joined = 0
    for _ in range(400):
        best = None
        for si, list_a in by_strip.items():
            list_b = by_strip.get(si + 1)
            if not list_b:
                continue
            v_b = bounds[si + 1]
            for a in list_a:
                for b in list_b:
                    if of[a["id"]] == of[b["id"]] or (a["id"], b["id"]) in blocked:
                        continue
                    d = abs(u_of(a) - u_of(b))
                    if d >= D or (best is not None and d >= best[2]):
                        continue
                    if ends(a, b, v_b):
                        best = (a, b, d)
        if best is None:
            break
        a, b, _ = best
        X = cl[of[a["id"]]]
        Y = cl[of[b["id"]]]
        strips2 = {cuts[i]["cp"]["si"] for i in X}
        if any(cuts[i]["cp"]["si"] in strips2 for i in Y):
            blocked.add((a["id"], b["id"]))
            continue
        M = X + Y
        touched = []
        seen_cp = set()
        for i in M:
            cp = cuts[i]["cp"]
            if id(cp) not in seen_cp:
                seen_cp.add(id(cp))
                touched.append(cp)
        pick = None
        ua, ub = u_of(a), u_of(b)
        for at in (0.5 * (ua + ub), ua, ub):
            res = []
            worst = 0.0
            for cp in touched:
                pin = cp["pin"][:]
                for i in M:
                    if cuts[i]["cp"] is cp:
                        pin[cuts[i]["k"]] = at
                cs = layout_of(cp, pin)
                w = badness(cp, cs) if cs is not None else math.inf
                if not math.isfinite(w):
                    worst = math.inf
                    break
                worst = max(worst, w)
                res.append((cp, pin, cs))
            if math.isfinite(worst) and (pick is None or worst < pick[0] - 1e-9):
                pick = (worst, res)
        if pick is None:
            blocked.add((a["id"], b["id"]))
            continue
        for cp, pin, cs in pick[1]:
            cp["pin"] = pin
            cp["cuts"] = cs
        keep, drop = of[a["id"]], of[b["id"]]
        for i in cl[drop]:
            of[i] = keep
        cl[keep] = M
        cl[drop] = []
        joined += 1
    return joined


def _clip_rects(rects: List[List[float]], axis: int, c: float, lo: bool) -> List[List[float]]:
    out = []
    for r in rects:
        nr = ([r[0], min(r[1], c), r[2], r[3]] if lo else [max(r[0], c), r[1], r[2], r[3]]) if axis == 0 else (
            [r[0], r[1], r[2], min(r[3], c)] if lo else [r[0], r[1], max(r[2], c), r[3]]
        )
        if nr[0] < nr[1] and nr[2] < nr[3]:
            out.append(nr)
    return out


def halve(p: dict, o: dict) -> Optional[List[dict]]:
    best = None
    for axis in (0, 1):
        t = cut_at_area(p["poly"], axis, p["area"] / 2.0, p["bb"][axis], p["bb"][axis + 2])
        s = split_axis(p["poly"], axis, t)
        if len(s["lo"]) != 1 or len(s["hi"]) != 1:
            continue
        A = mk_piece(s["lo"][0], p["strip"], _clip_rects(p["rects"], axis, s["c"], True))
        B = mk_piece(s["hi"][0], p["strip"], _clip_rects(p["rects"], axis, s["c"], False))
        if max_dim(A["bb"]) > o["maxLen"] * 1.0001 or max_dim(B["bb"]) > o["maxLen"] * 1.0001:
            continue
        waste = bb_area(A["bb"]) - A["area"] + bb_area(B["bb"]) - B["area"]
        if best is None or waste < best[0]:
            best = (waste, [A, B])
    return best[1] if best is not None else None


# Relative tolerance for ties: V8 and CPython differ in the last bits of sin/cos/atan2, so exact
# ties (twin offcuts) must resolve by order, not by float noise, to keep both engines in step.
TIE = 1e-9


def absorb(pieces: List[dict], o: dict) -> List[dict]:
    lim = small_limit(o)
    big = big_limit(o)
    # Pieces given up on, keyed by id() but holding the piece itself: a bare id() set lets
    # Python reuse a freed piece's id for a new merged piece, which would then be skipped
    # wrongly (engine.js uses an object Set, so the two engines drifted apart on large plans).
    skip: Dict[int, dict] = {}
    for _ in range(400):
        target = -1
        for i, p in enumerate(pieces):
            if p["area"] < lim and id(p) not in skip and (target < 0 or p["area"] < pieces[target]["area"] - TIE * max(1.0, pieces[target]["area"])):
                target = i
        if target < 0:
            break
        p = pieces[target]
        best = -1
        best_score = -math.inf
        for j, q in enumerate(pieces):
            if j == target or not bb_touch(p["bb"], q["bb"]):
                continue
            sh = shared_length(p["poly"], q["poly"])
            if sh <= 1e-9:
                continue
            mb = bb_union(p["bb"], q["bb"])
            ma = p["area"] + q["area"]
            if max_dim(mb) > o["maxLen"] * 1.0001 and not (o["mode"] != "min" and ma > big):
                continue
            sc = sh / math.sqrt(p["area"] + 1e-9) - (bb_area(mb) - ma) / max(ma, 1e-12) - 0.4 * ma / o["T"]
            if o["mode"] == "max" and ma > big:
                sc -= 0.5
            if sc > best_score + TIE:
                best_score = sc
                best = j
        if best < 0:
            skip[id(p)] = p
            continue
        q = pieces[best]
        merged = dissolve([p["poly"], q["poly"]])
        if len(merged) != 1:
            skip[id(p)] = p
            continue
        np_piece = mk_piece(merged[0], q["strip"], p["rects"] + q["rects"])
        repl = [np_piece]
        if (np_piece["area"] > big and o["mode"] != "min") or (o["mode"] == "min" and np_piece["area"] >= 2.0 * o["T"]) or max_dim(np_piece["bb"]) > o["maxLen"] * 1.0001:
            h = halve(np_piece, o)
            if h is not None and h[0]["area"] >= lim * 0.999 and h[1]["area"] >= lim * 0.999:
                repl = h
            elif max_dim(np_piece["bb"]) > o["maxLen"] * 1.0001:
                skip[id(p)] = p
                continue
        pieces = [x for idx, x in enumerate(pieces) if idx not in (target, best)] + repl
    return pieces


def piece_len(p: dict) -> float:
    if p["len"] is None:
        m = min_rect(p["poly"])
        p["len"] = max(m["w"], m["h"])
    return p["len"]


def split_long(pieces: List[dict], o: dict) -> List[dict]:
    out: List[dict] = []
    queue = pieces[:]
    guard = 0
    while queue and guard < 200:
        guard += 1
        p = queue.pop(0)
        if piece_len(p) <= o["maxLen"] * 1.0005:
            out.append(p)
            continue
        best = None
        for axis in (0, 1):
            t = cut_at_area(p["poly"], axis, p["area"] / 2.0, p["bb"][axis], p["bb"][axis + 2])
            s = split_axis(p["poly"], axis, t)
            if len(s["lo"]) != 1 or len(s["hi"]) != 1:
                continue
            A = mk_piece(s["lo"][0], p["strip"], _clip_rects(p["rects"], axis, s["c"], True))
            B = mk_piece(s["hi"][0], p["strip"], _clip_rects(p["rects"], axis, s["c"], False))
            L = max(piece_len(A), piece_len(B))
            if best is None or L < best[0]:
                best = (L, [A, B])
        if best is None:
            out.append(p)
        else:
            queue.extend(best[1])
    return out + queue


def cost_of(pieces: List[dict], o: dict) -> float:
    c = 0.0
    lim = small_limit(o)
    big = big_limit(o)
    A = sum(p["area"] for p in pieces)
    N = COUNT[o["mode"]](A / o["T"])
    ideal = A / N
    for p in pieces:
        w = p["bb"][2] - p["bb"][0]
        h = p["bb"][3] - p["bb"][1]
        aspect = max(w, h) / max(1e-9, min(w, h))
        c += 1.0 + 0.5 * (bb_area(p["bb"]) - p["area"]) / o["T"] + 0.6 * abs(p["area"] - ideal) / ideal + 0.08 * max(0.0, aspect - 2.5)
        if max(max_dim(p["bb"]), piece_len(p)) > o["maxLen"] * 1.0005:
            c += 3.0
        if p["area"] < lim:
            c += 0.6 if o["mode"] == "min" else 0.4
        if p["area"] > big:
            c += 2.0 if o["mode"] == "max" else 0.4
        if p["area"] < 0.25 * o["T"]:
            c += 0.3
    return c + 1.5 * abs(len(pieces) - N)


def share_out(weights: List[float], N: int, floor: int) -> List[int]:
    if not weights:
        return []
    W = sum(weights) or 1.0
    x = [w * N / W for w in weights]
    n = [max(floor, int(math.floor(v))) for v in x]
    tot = sum(n)
    while tot > N:
        i = -1
        for j, v in enumerate(n):
            if v > floor and (i < 0 or x[j] - v < x[i] - n[i]):
                i = j
        if i < 0:
            break
        n[i] -= 1
        tot -= 1
    while tot < N:
        i = 0
        for j, v in enumerate(n):
            if x[j] - v > x[i] - n[i]:
                i = j
        n[i] += 1
        tot += 1
    return n


def balance_strip(comps: List[Polygon], rest: List[Polygon], unit: float) -> Tuple[List[Polygon], List[Polygon], List[int]]:
    rest = rest[:]
    out_comps: List[Polygon] = []
    counts: List[int] = []
    for comp in comps:
        a = poly_area(comp)
        nc = int(math.floor(a / unit + 1e-9))
        surplus = a - nc * unit
        if surplus <= unit * 1e-9:
            out_comps.append(comp)
            counts.append(max(nc, 0))
            continue
        lower: List[Polygon] = []
        slabs: List[Polygon] = [comp]
        if nc > 0:
            cb = bbox(comp)
            t = cut_at_area(comp, 1, nc * unit, cb[1], cb[3])
            sp = split_axis(comp, 1, t)
            lower, slabs = sp["lo"], sp["hi"]
        ok = (nc == 0 or len(lower) == 1) and len(slabs) > 0 and len(rest) > 0
        new_rest = rest[:]
        if ok:
            for s in slabs:
                sb = bbox(s)
                best_j = -1
                best_sh = 0.0
                for j, rj in enumerate(new_rest):
                    rb = bbox(rj)
                    if rb[1] > sb[3] + 1e-9 or rb[0] > sb[2] or rb[2] < sb[0]:
                        continue
                    sh = shared_length(s, rj)
                    if sh > best_sh:
                        best_sh = sh
                        best_j = j
                if best_j < 0:
                    ok = False
                    break
                merged = dissolve([new_rest[best_j], s])
                if len(merged) != 1:
                    ok = False
                    break
                new_rest[best_j] = merged[0]
        if ok:
            rest = new_rest
            if nc > 0:
                out_comps.append(lower[0])
                counts.append(nc)
        else:
            out_comps.append(comp)
            counts.append(_round_js(a / unit))
    return out_comps, rest, counts


def segment_zone(Z: Polygon, ang: float, k: int, o: dict, align: bool = False) -> dict:
    R = rotate_poly(Z, ang)
    A = poly_area(R)
    b = bbox(R)
    V = b[3] - b[1]
    N = o["forcedN"] if o.get("forcedN") is not None else COUNT[o["mode"]](A / o["T"])
    k = max(1, min(k, N))
    nat = []
    prev = 0.0
    for i in range(1, k + 1):
        cum = A if i == k else area_below(R, 1, b[1] + V * i / k)
        nat.append(max(0.0, cum - prev))
        prev = cum
    m = share_out(nat, N, 1)
    unit = A / max(1, N)
    bounds = [b[1]]
    cum = 0.0
    lo_v = b[1]
    for i in range(k - 1):
        cum += m[i] * unit
        lo_v = cut_at_area(R, 1, cum, lo_v, b[3])
        bounds.append(lo_v)
    bounds.append(b[3])
    strips: List[List[dict]] = []
    rest: List[Polygon] = [R]
    used = 0
    balanced_prev = False
    multi_comp = False
    for i in range(k):
        if i < k - 1:
            lo: List[Polygon] = []
            hi: List[Polygon] = []
            for Q in rest:
                s = split_axis(Q, 1, bounds[i + 1])
                lo.extend(s["lo"])
                hi.extend(s["hi"])
            comps, rest = lo, hi
        else:
            comps, rest = rest, []
        if not comps:
            strips.append([])
            continue
        if len(comps) > 1:
            multi_comp = True
        if rest:
            if len(comps) == 1 and not balanced_prev:
                counts = [m[i]]
            else:
                comps, rest, counts = balance_strip(comps, rest, unit)
                balanced_prev = True
        else:
            rem = max(0, N - used)
            counts = [rem] if len(comps) == 1 else share_out([poly_area(c) for c in comps], rem, 0)
        used += sum(counts)
        strips.append([cell_plan(C, o, counts[j] if j < len(counts) else 0) for j, C in enumerate(comps)])
    aligned = align_cuts(strips, bounds, o, ALIGN * math.sqrt(max(unit, 1e-12))) if (align and k > 1) else 0
    pieces: List[dict] = []
    for i, row in enumerate(strips):
        for cp in row:
            cut_cells(cp, i, pieces)
    final = split_long(absorb(pieces, o), o)
    err = max((abs(p["area"] - unit) / unit for p in final), default=0.0) if unit > 0.0 else 0.0
    return {
        "ang": ang,
        "k": k,
        "R": R,
        "pieces": final,
        "cost": cost_of(final, o),
        "aligned": aligned,
        "err": err,
        "countOk": len(final) == N,
        "multiComp": multi_comp,
    }


def strip_counts(Z: Polygon, ang: float, o: dict) -> List[int]:
    _, V = extent_at(Z, ang)
    A = poly_area(Z)
    N = o["forcedN"] if o.get("forcedN") is not None else COUNT[o["mode"]](A / o["T"])
    kmin = max(1, int(math.ceil(V / o["maxLen"] - 1e-9)))
    kmax = max(N, kmin)
    k0 = min(kmax, max(kmin, _round_js(V / math.sqrt(max(1e-12, A) / max(1, N)))))
    return sorted({k for k in (k0 - 1, k0, k0 + 1) if kmin <= k <= kmax})


def best_segmentation(Z: Polygon, o: dict, cancel_check: Optional[Callable[[], bool]] = None) -> dict:
    A = poly_area(Z)
    mr = min_rect(Z)
    long_ang = mr["ang"] if mr["w"] >= mr["h"] else (mr["ang"] + math.pi / 2.0) % math.pi
    N = o["forcedN"] if o.get("forcedN") is not None else COUNT[o["mode"]](A / o["T"])
    fits = max(mr["w"], mr["h"]) <= o["maxLen"] * 1.0001
    if o.get("angle") is None and fits and A <= min(big_limit(o), 2.0 * o["T"] if o["mode"] == "min" else math.inf) and N <= 1:
        R = rotate_poly(Z, long_ang)
        pieces = [mk_piece(R, 0)]
        return {"ang": long_ang, "k": 1, "R": R, "pieces": pieces, "cost": cost_of(pieces, o), "single": True}
    best = None

    def try_ang(ang: float) -> None:
        nonlocal best
        if cancel_check and cancel_check():
            raise CancelledError("cancelled")
        ang = ang % math.pi
        for k in strip_counts(Z, ang, o):
            r = segment_zone(Z, ang, k, o)
            if k > 1 and r["multiComp"] and (r["err"] > 1e-3 or not r["countOk"]):
                flipped = segment_zone(Z, ang + math.pi, k, o)
                if flipped["cost"] < r["cost"] - 1e-9:
                    r = flipped
            if best is None or r["cost"] < best["cost"] - 1e-9:
                best = r

    def line_up(r: dict) -> dict:
        if not o["align"] or r["k"] < 2:
            return r
        a = segment_zone(Z, r["ang"], r["k"], o, align=True)
        if a["aligned"]:
            a["cost"] = r["cost"]
            return a
        return r

    if o.get("angle") is not None:
        try_ang(o["angle"])
        return line_up(best)
    cand = set()
    step = 10 if o.get("coarse") else 6
    if N > 400:
        step = max(step, 15)
    elif N > 120:
        step = max(step, 10)
    for d in range(0, 180, step):
        cand.add(float(d))
    cand.add(_round_js(((mr["ang"] * R2D) % 180.0) * 10.0) / 10.0)
    cand.add(_round_js((((mr["ang"] * R2D) + 90.0) % 180.0) * 10.0) / 10.0)
    for d in sorted(cand):
        try_ang(d * D2R)
    if not o.get("coarse"):
        b0 = best["ang"]
        refine = (-3, -2, -1, 1, 2, 3) if N <= 120 else (-2, 2)
        for dd in refine:
            try_ang(b0 + dd * D2R)
    return line_up(best)


# ================================================================================================
# Orientation zones
# ================================================================================================
def chord_split_at(P: Polygon, phi: float, v_cut: float, target_u: float, u_tol: float, min_chord_len: float) -> Optional[dict]:
    c = math.cos(phi)
    s = math.sin(phi)
    R = rotate_poly(P, phi)
    sp = split_axis(R, 1, v_cut)
    if not sp["lo"] or not sp["hi"]:
        return None
    cv = sp["c"]
    xs: List[float] = []
    for ring in R:
        n = len(ring)
        j = n - 1
        for i in range(n):
            a, b = ring[j], ring[i]
            if (a[1] > cv) != (b[1] > cv):
                xs.append(a[0] + (cv - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
            j = i
    xs.sort()
    chord = None
    best_dist = math.inf
    for k in range(0, len(xs) - 1, 2):
        xa, xb = xs[k], xs[k + 1]
        if xb - xa <= min_chord_len:
            continue
        if u_tol >= 0.0:
            if abs(xa - target_u) < u_tol:
                chord = [xa, xb]
                break
        else:
            d = 0.0 if (xa <= target_u <= xb) else min(abs(xa - target_u), abs(xb - target_u))
            if d < best_dist:
                best_dist = d
                chord = [xa, xb]
    if chord is None:
        return None
    pieces = [{"p": p, "lo": True} for p in sp["lo"]] + [{"p": p, "lo": False} for p in sp["hi"]]

    def edges_on(P2: Polygon) -> List[Tuple[float, float]]:
        L: List[Tuple[float, float]] = []
        for ring in P2:
            n = len(ring)
            for i in range(n):
                a, b = ring[i], ring[(i + 1) % n]
                if a[1] == cv and b[1] == cv:
                    L.append((min(a[0], b[0]), max(a[0], b[0])))
        return L

    ed = [edges_on(x["p"]) for x in pieces]
    parent = list(range(len(pieces)))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(len(pieces)):
        if not pieces[i]["lo"]:
            continue
        for j in range(len(pieces)):
            if pieces[j]["lo"]:
                continue
            for a0, a1 in ed[i]:
                for b0, b1 in ed[j]:
                    lo = max(a0, b0)
                    hi = min(a1, b1)
                    if hi - lo <= 1e-9:
                        continue
                    mid = 0.5 * (lo + hi)
                    if not (chord[0] < mid < chord[1]):
                        parent[find(i)] = find(j)
    groups: Dict[int, dict] = {}
    for i, x in enumerate(pieces):
        g = find(i)
        if g not in groups:
            groups[g] = {"polys": [], "lo": x["lo"]}
        groups[g]["polys"].append(x["p"])
    if len(groups) != 2:
        return None
    zones = []
    for grp in groups.values():
        d = dissolve(grp["polys"]) if len(grp["polys"]) > 1 else grp["polys"]
        if len(d) != 1:
            return None
        zones.append({"poly": unrotate_poly(d[0], phi), "lo": grp["lo"]})
    a_pt = unrotate_pt([chord[0], cv], phi)
    b_pt = unrotate_pt([chord[1], cv], phi)
    nrm = [-s, c]
    res = [{"poly": z["poly"], "lo": z["lo"], "chord": {"a": a_pt, "b": b_pt, "n": nrm if z["lo"] else [-nrm[0], -nrm[1]]}}
           for z in zones]
    res.sort(key=lambda x: 0 if x["lo"] else 1)
    return {"zones": res, "chord": chord}


def shift_chord_to_exact_area(P: Polygon, phi: float, rv0: float, chord0: List[float], target_lo_area: float, unit_area: float) -> Optional[List[dict]]:
    span = poly_span(P)
    min_chord = max(1e-4, span * 1e-4)
    chord_mid_u = 0.5 * (chord0[0] + chord0[1])

    def eval_at(v_try: float) -> Optional[Tuple[float, List[dict]]]:
        res = chord_split_at(P, phi, v_try, chord_mid_u, -1.0, min_chord)
        return (poly_area(res["zones"][0]["poly"]), res["zones"]) if res is not None else None

    base = eval_at(rv0)
    if base is None:
        return None
    if abs(base[0] - target_lo_area) <= unit_area * 1e-5:
        return base[1]
    direction = 1.0 if target_lo_area > base[0] else -1.0
    step = 0.04 * span
    v_prev, a_prev, z_prev = rv0, base[0], base[1]
    bracket = None
    for k in range(1, 16):
        v_try = rv0 + direction * step * k
        ev = eval_at(v_try)
        if ev is None:
            v_try = 0.5 * (v_prev + v_try)
            ev = eval_at(v_try)
            if ev is None:
                return None
        if (direction > 0 and ev[0] >= target_lo_area) or (direction < 0 and ev[0] <= target_lo_area):
            bracket = (v_prev, v_try, a_prev, ev[0], z_prev, ev[1])
            break
        v_prev, a_prev, z_prev = v_try, ev[0], ev[1]
    if bracket is None:
        return None
    v_a, v_b, a_a, a_b, z_a, best_z = bracket
    best_err = abs(a_b - target_lo_area)
    if abs(a_a - target_lo_area) < best_err:
        best_err = abs(a_a - target_lo_area)
        best_z = z_a
    v_tol = max(1e-10, span * 1e-11)
    for _ in range(32):
        if abs(v_b - v_a) <= v_tol:
            break
        v_m = 0.5 * (v_a + v_b)
        ev = eval_at(v_m)
        if ev is None:
            break
        err = abs(ev[0] - target_lo_area)
        if err < best_err:
            best_err = err
            best_z = ev[1]
        if err <= unit_area * 1e-6:
            return ev[1]
        if (ev[0] < target_lo_area) == (a_a < a_b):
            v_a, a_a = v_m, ev[0]
        else:
            v_b, a_b = v_m, ev[0]
    return best_z if best_err <= unit_area * 1e-4 else None


def reflex_corners(P: Polygon, min_turn: float) -> List[dict]:
    r = P[0]
    n = len(r)
    out = []
    for i in range(n):
        a = r[(i + n - 1) % n]
        b = r[i]
        c = r[(i + 1) % n]
        d1 = [b[0] - a[0], b[1] - a[1]]
        d2 = [c[0] - b[0], c[1] - b[1]]
        turn = math.atan2(d1[0] * d2[1] - d1[1] * d2[0], d1[0] * d2[0] + d1[1] * d2[1])
        if turn < -min_turn:
            out.append({"i": i, "p": b, "d1": d1, "d2": d2, "turn": turn})
    return out


def _mr_waste(P: Polygon) -> float:
    return min_rect(P)["area"] - poly_area(P)


def touches_line(P: Polygon, ch: dict) -> bool:
    dx = ch["b"][0] - ch["a"][0]
    dy = ch["b"][1] - ch["a"][1]
    L = math.hypot(dx, dy)
    if L <= 1e-12:
        return False
    tol = max(1e-4, L * 1e-5)
    on = 0
    for p in P[0]:
        d = abs((p[0] - ch["a"][0]) * dy - (p[1] - ch["a"][1]) * dx) / L
        t = ((p[0] - ch["a"][0]) * dx + (p[1] - ch["a"][1]) * dy) / (L * L)
        if d < tol and -1e-3 < t < 1.0 + 1e-3:
            on += 1
    return on >= 2


def zones_of(P: Polygon, o: dict, depth: int = 0, chords: Optional[List[dict]] = None, cancel_check: Optional[Callable[[], bool]] = None) -> List[dict]:
    if chords is None:
        chords = []
    A = poly_area(P)
    N = o["forcedN"] if o.get("forcedN") is not None else COUNT[o["mode"]](A / o["T"])
    one = [{"poly": P, "chords": chords, "forcedN": o.get("forcedN")}]
    if o.get("angle") is not None or not o["zones"] or depth >= 3 or N < 3 or A < 2.5 * o["T"]:
        return one
    w0 = _mr_waste(P)
    if w0 < 0.08 * A:
        return one
    base = best_segmentation(P, {**o, "coarse": True, "forcedN": N}, cancel_check=cancel_check)["cost"]
    unit_area = A / N
    span = poly_span(P)
    cands = []
    for rc in reflex_corners(P, 12.0 * D2R):
        l1 = math.hypot(rc["d1"][0], rc["d1"][1]) or 1.0
        l2 = math.hypot(rc["d2"][0], rc["d2"][1]) or 1.0
        dirs = (
            math.atan2(rc["d1"][1], rc["d1"][0]),
            math.atan2(-rc["d2"][1], -rc["d2"][0]),
            math.atan2(rc["d1"][1] / l1 - rc["d2"][1] / l2, rc["d1"][0] / l1 - rc["d2"][0] / l2),
        )
        for phi in dirs:
            c, s = math.cos(phi), math.sin(phi)
            ru = rc["p"][0] * c + rc["p"][1] * s
            rv0 = -rc["p"][0] * s + rc["p"][1] * c
            cs = chord_split_at(P, phi, rv0, ru, max(1e-4, span * 5e-5), max(1e-4, span * 1e-4))
            if cs is None:
                continue
            a0 = poly_area(cs["zones"][0]["poly"])
            a1 = poly_area(cs["zones"][1]["poly"])
            if min(a0, a1) < max(1.2 * o["T"], 0.08 * A):
                continue
            gain = w0 - _mr_waste(cs["zones"][0]["poly"]) - _mr_waste(cs["zones"][1]["poly"])
            if gain > 0.05 * A:
                cands.append({"z": cs["zones"], "chord": cs["chord"], "phi": phi, "rv0": rv0, "a0": a0, "gain": gain})
    cands.sort(key=lambda x: x["gain"], reverse=True)
    best = None
    for cand in cands[:4]:
        def eval_split(zs: List[dict], ns: List[Optional[int]], exact: bool) -> None:
            nonlocal best
            c_val = sum(
                best_segmentation(z["poly"], {**o, "coarse": True, "forcedN": ns[idx]}, cancel_check=cancel_check)["cost"]
                for idx, z in enumerate(zs)
            )
            if best is None or c_val < best["cost"] - 1e-9:
                best = {"z": zs, "ns": ns, "exact": exact, "cost": c_val}

        eval_split(cand["z"], [None, None], False)
        n0 = max(1, min(N - 1, _round_js(cand["a0"] / unit_area)))
        n1 = N - n0
        shifted = shift_chord_to_exact_area(P, cand["phi"], cand["rv0"], cand["chord"], n0 * unit_area, unit_area)
        if shifted is not None:
            sa0 = poly_area(shifted[0]["poly"])
            sa1 = poly_area(shifted[1]["poly"])
            if min(sa0, sa1) >= max(0.85 * unit_area, 0.05 * A):
                eval_split(shifted, [n0, n1], True)
    margin = min(0.5, 0.2 + 0.015 * N) if (best and best["exact"]) else (0.3 + 0.03 * N)
    if best is None or best["cost"] > base - margin:
        return one
    out = []
    for idx, z in enumerate(best["z"]):
        keep = [ch for ch in chords if touches_line(z["poly"], ch)]
        out.extend(zones_of(z["poly"], {**o, "forcedN": best["ns"][idx]}, depth + 1, keep + [z["chord"]], cancel_check=cancel_check))
    return out


def push_chords(F: Polygon, chords: List[dict], d: float, P: Polygon) -> Polygon:
    if not chords or d <= 0.0:
        return F

    def on_p(q: Point) -> bool:
        return boundary_dist(q, P) < 0.05

    return [ring for ring in (_push_ring(r, chords, d, P, on_p) for r in F)]


def _push_ring(r: Ring, chords: List[dict], d: float, P: Polygon, on_p: Callable[[Point], bool]) -> Ring:
    for ch in chords:
        dx = ch["b"][0] - ch["a"][0]
        dy = ch["b"][1] - ch["a"][1]
        L = math.hypot(dx, dy)
        if L < 1e-9:
            continue
        nx, ny = ch["n"][0], ch["n"][1]

        def sd(x):
            return (x[0] - ch["a"][0]) * nx + (x[1] - ch["a"][1]) * ny

        def on_line(p: Point) -> bool:
            t = ((p[0] - ch["a"][0]) * dx + (p[1] - ch["a"][1]) * dy) / (L * L)
            return abs(sd(p)) < 1e-3 and -1e-3 < t < 1.0 + 1e-3

        n = len(r)
        on = [on_line(pt) for pt in r]
        if sum(1 for v in on if v) < 2:
            continue

        def walk(p: Point, frm: Point) -> Optional[Ring]:
            for R in P or ():
                m = len(R)
                for j in range(m):
                    a = R[j]
                    b = R[(j + 1) % m]
                    L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
                    if not L2:
                        continue
                    t = ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L2
                    if t < -1e-9 or t > 1.0 + 1e-9:
                        continue
                    px = a[0] + t * (b[0] - a[0]) - p[0]
                    py = a[1] + t * (b[1] - a[1]) - p[1]
                    if px * px + py * py > 1e-6:
                        continue
                    fwd = (p[0] - frm[0]) * (b[0] - a[0]) + (p[1] - frm[1]) * (b[1] - a[1]) > 0.0
                    path: Ring = []
                    cur = p
                    k = (j + 1) % m if fwd else j
                    for step in range(m + 1):
                        nx_pt = R[k]
                        s0 = sd(cur)
                        s1 = sd(nx_pt)
                        if s1 >= d and abs(s1 - s0) > 1e-12:
                            f = (d - s0) / (s1 - s0)
                            path.append([cur[0] + f * (nx_pt[0] - cur[0]), cur[1] + f * (nx_pt[1] - cur[1])])
                            return path
                        if s1 < -1e-6 and step > 0:
                            return None
                        path.append(nx_pt)
                        cur = nx_pt
                        k = (k + 1) % m if fwd else (k + m - 1) % m
                    return None
            return None

        def extend(p: Point, frm: Point) -> Optional[Ring]:
            ex, ey = p[0] - frm[0], p[1] - frm[1]
            den = ex * nx + ey * ny
            el = math.hypot(ex, ey)
            if abs(den) > 0.2 * el:
                t = d / den
                x = [p[0] + t * ex, p[1] + t * ey]
                if t > 0.0 and math.hypot(x[0] - p[0], x[1] - p[1]) < 6.0 * d:
                    return [x]
            return None

        out: Ring = []
        for i in range(n):
            p = r[i]
            if not on[i]:
                out.append(p)
                continue
            prev_on = on[(i + n - 1) % n]
            next_on = on[(i + 1) % n]
            if not prev_on and not next_on:
                out.append(p)
                continue
            q = [p[0] + nx * d, p[1] + ny * d]
            if prev_on and next_on:
                out.append(q)
                continue
            other = r[(i + n - 1) % n] if not prev_on else r[(i + 1) % n]
            via_area = on_p(p) and on_p(other) and on_p([0.5 * (p[0] + other[0]), 0.5 * (p[1] + other[1])])
            path = (walk(p, other) if via_area else None) or extend(p, other) or [q]
            if not prev_on:
                out.append(p)
                out.extend(path)
            else:
                out.extend(reversed(path))
                out.append(p)
        r = clean_ring(out, 1e-9)
    return r


def fly_polygon(R: Polygon, piece: dict, half: float) -> List[Polygon]:
    if half <= 0.0:
        return [piece["poly"]]
    rects = [[r[0] - half, r[1] + half, r[2] - half, r[3] + half] for r in piece["rects"]]
    all_p = clip_to_rects(R, rects)
    t = interior_point(piece["poly"])
    keep = [Q for Q in all_p if in_poly(t, Q)]
    return keep if keep else [piece["poly"]]


def order_pieces(pieces: List[dict]) -> List[dict]:
    c = [centroid(p["poly"]) for p in pieces]
    strips = sorted({p["strip"] for p in pieces})
    out: List[dict] = []
    for k, s in enumerate(strips):
        idx = [i for i, p in enumerate(pieces) if p["strip"] == s]
        sign = -1 if (k % 2) else 1
        idx.sort(key=lambda i: sign * c[i][0])
        for i in idx:
            out.append(pieces[i])
    return out


def plan_part(P: Polygon, o: dict, cancel_check: Optional[Callable[[], bool]] = None) -> dict:
    zones = zones_of(P, o, cancel_check=cancel_check)
    segs: List[dict] = []
    half = o["overlap"] / 2.0
    for zi, z in enumerate(zones):
        zo = {**o, "forcedN": z["forcedN"]} if z.get("forcedN") is not None else o
        r = best_segmentation(z["poly"], zo, cancel_check=cancel_check)
        z["ang"] = r["ang"]
        z["k"] = r["k"]
        for p in order_pieces(r["pieces"]):
            core = unrotate_poly(p["poly"], r["ang"])
            if half <= 0.0:
                fly = core
            else:
                fly = unrotate_poly(fly_polygon(r["R"], p, half)[0], r["ang"])
                fly = push_chords(fly, z["chords"], half, P)
            segs.append({
                "zone": zi,
                "ang": r["ang"],
                "core": core,
                "fly": fly,
                "area": p["area"],
                "flyArea": poly_area(fly),
                "bbZone": p["bb"],
                "strip": p["strip"],
            })
    if segs:
        ref_pts = [pt for ring in P for pt in ring]
        tol = max(poly_span(P) * 1e-9, 1e-9)
        snapped_cores = snap_vertices([s["core"] for s in segs], ref_pts, tol)
        snapped_flys = snap_vertices([s["fly"] for s in segs], ref_pts, tol) if half > 0.0 else snapped_cores
        for i, s in enumerate(segs):
            s["core"] = snapped_cores[i]
            s["fly"] = snapped_flys[i]
            s["area"] = poly_area(s["core"])
            s["flyArea"] = poly_area(s["fly"])
    return {"zones": zones, "segs": segs}


# ================================================================================================
# Ground control (GCPs & QC points) + RTK bases
# ================================================================================================
def gcp_need(area: float, g: dict) -> int:
    return max(g["minGcp"], _round_js(g["density"] * area / 1e6) if g["density"] > 0.0 else 0)


def common_edges(A: Polygon, B: Polygon, tol: float = 0.05) -> List[Ring]:
    pieces: List[Ring] = []
    for ra in A:
        n = len(ra)
        for i in range(n):
            a, b = ra[i], ra[(i + 1) % n]
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            if L < 0.5:
                continue
            ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
            for rb in B:
                m = len(rb)
                for j in range(m):
                    c, d = rb[j], rb[(j + 1) % m]
                    cx, cy = c[0] - a[0], c[1] - a[1]
                    dx, dy = d[0] - a[0], d[1] - a[1]
                    if abs(ux * cy - uy * cx) > tol or abs(ux * dy - uy * dx) > tol:
                        continue
                    tc = ux * cx + uy * cy
                    td = ux * dx + uy * dy
                    lo = max(0.0, min(tc, td))
                    hi = min(L, max(tc, td))
                    if hi - lo < 0.5:
                        continue
                    pieces.append([[a[0] + ux * lo, a[1] + uy * lo], [a[0] + ux * hi, a[1] + uy * hi]])

    def close(p, q):
        return abs(p[0] - q[0]) < 0.1 and abs(p[1] - q[1]) < 0.1
    chains: List[Ring] = []
    while pieces:
        ch = pieces.pop()
        grew = True
        while grew:
            grew = False
            for k, pq in enumerate(pieces):
                p, q = pq
                s, e = ch[0], ch[-1]
                if close(e, p):
                    ch = ch + [q]
                elif close(e, q):
                    ch = ch + [p]
                elif close(s, q):
                    ch = [p] + ch
                elif close(s, p):
                    ch = [q] + ch
                else:
                    continue
                pieces.pop(k)
                grew = True
                break
        chains.append(ch)
    return chains


def shared_sites(P: Polygon, segs: List[dict], g: dict, near: float, geo: List[dict]) -> Tuple[List[dict], List[dict]]:
    sites: List[dict] = []
    edges: List[dict] = []
    if not g["shared"] or g["perEdge"] <= 0:
        return edges, sites
    bbs = [bbox(s["core"]) for s in segs]
    for i in range(len(segs)):
        for j in range(i + 1, len(segs)):
            a, b = bbs[i], bbs[j]
            if a[0] > b[2] + 1.0 or b[0] > a[2] + 1.0 or a[1] > b[3] + 1.0 or b[1] > a[3] + 1.0:
                continue
            edge_ins = max(geo[i]["ins"], geo[j]["ins"]) if geo else g["inset"]
            for C in common_edges(segs[i]["core"], segs[j]["core"]):
                L = line_length(C)
                if L < 1.0:
                    continue

                def end_in(from_end: bool) -> Optional[float]:
                    def at(s_val):
                        return point_at(C, L - s_val if from_end else s_val)[0]
                    if boundary_dist(at(0.0), P) >= edge_ins - 1e-6:
                        return 0.0
                    lo, hi = 0.0, L / 2.0
                    if boundary_dist(at(hi), P) < edge_ins - 1e-6:
                        return None
                    for _ in range(32):
                        m = 0.5 * (lo + hi)
                        if boundary_dist(at(m), P) >= edge_ins:
                            hi = m
                        else:
                            lo = m
                    return hi

                e0, e1 = end_in(False), end_in(True)
                if e0 is None or e1 is None:
                    continue
                s0, s1 = e0, L - e1
                if s1 < s0:
                    continue
                if s1 - s0 < near and e0 == 0.0 and e1 == 0.0:
                    continue
                k = 1 if s1 - s0 < near else g["perEdge"]
                edges.append({"C": C, "L": L, "i": i, "j": j, "s0": s0, "s1": s1, "k": k, "ins": edge_ins})
                e_idx = len(edges) - 1
                for t in range(k):
                    s_pos = 0.5 * (s0 + s1) if k == 1 else s0 + (s1 - s0) * t / (k - 1)
                    sites.append({
                        "p": point_at(C, s_pos)[0],
                        "junction": k > 1 and ((t == 0 and e0 == 0.0) or (t == k - 1 and e1 == 0.0)),
                        "ins": edge_ins,
                        "on": [(e_idx, s_pos)],
                    })
    same = max(3.0, g["overlap"] / 2.0)
    sites.sort(key=lambda s: 1 if s["junction"] else 0, reverse=True)
    out: List[dict] = []
    for s in sites:
        q = next((x for x in out if math.hypot(x["p"][0] - s["p"][0], x["p"][1] - s["p"][1]) < same), None)
        if q is not None:
            q["on"].extend(s["on"])
            q["ins"] = min(q["ins"], s["ins"])
        else:
            out.append(s)
    return edges, out


def block_shape(s: dict, g: dict, has_neighbor: bool = True) -> dict:
    core = s["core"]
    A = max(poly_area(core), 1.0)
    b = bbox(core)
    h = max(2.0, math.sqrt(A / 160.0))
    S: Ring = []
    x = b[0] + h / 2.0
    while x < b[2]:
        y = b[1] + h / 2.0
        while y < b[3]:
            if in_poly([x, y], core):
                S.append([x, y])
            y += h
        x += h
    for p in core[0]:
        S.append(p[:])
    c = centroid(core)
    if not in_poly(c, core):
        c = interior_point(core)
    mr = min_rect(core)
    W = max(1.0, min(mr["w"], mr["h"]))
    L_side = max(1.0, max(mr["w"], mr["h"]))
    aspect = L_side / W
    ins = min(g["inset"], 0.15 * W)
    ins_c = ins if (g["shared"] or not has_neighbor) else min(max(ins, g["overlap"] / 2.0 + 3.0), 0.35 * W)
    f = min(max(ins_c, 0.15 * W), 0.35 * W)
    return {"core": core, "S": S, "c": c, "W": W, "aspect": aspect, "f": f, "h": h, "A": A, "ins": ins, "insC": ins_c}


def mec(pts: List[Point], rng: Optional[_Rng] = None) -> List[float]:
    """Smallest enclosing circle, Welzl iterative (deterministic with seeded _Rng)."""
    if rng is None:
        rng = _Rng(1)
    p = [q[:] for q in pts]
    for i in range(len(p) - 1, 0, -1):
        j = int(math.floor(rng.next() * (i + 1)))
        p[i], p[j] = p[j], p[i]
    c = None

    def in_c(q: Point, cc: Optional[List[float]]) -> bool:
        return cc is not None and math.hypot(q[0] - cc[0], q[1] - cc[1]) <= cc[2] + 1e-7

    def two(a: Point, b: Point) -> List[float]:
        return [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * math.hypot(a[0] - b[0], a[1] - b[1])]

    def three(a: Point, b: Point, q: Point) -> List[float]:
        ax, ay = a[0], a[1]
        bx, by = b[0] - ax, b[1] - ay
        cx, cy = q[0] - ax, q[1] - ay
        d = 2.0 * (bx * cy - by * cx)
        if abs(d) < 1e-12:
            return max((two(a, b), two(a, q), two(b, q)), key=lambda u: u[2])
        ux = (cy * (bx * bx + by * by) - by * (cx * cx + cy * cy)) / d
        uy = (bx * (cx * cx + cy * cy) - cx * (bx * bx + by * by)) / d
        return [ux + ax, uy + ay, math.hypot(ux, uy)]

    for i in range(len(p)):
        if in_c(p[i], c):
            continue
        c = [p[i][0], p[i][1], 0.0]
        for j in range(i):
            if in_c(p[j], c):
                continue
            c = two(p[i], p[j])
            for k in range(j):
                if not in_c(p[k], c):
                    c = three(p[i], p[j], p[k])
    return c if c is not None else [0.0, 0.0, 0.0]


def place_control(P: Polygon, segs: List[dict], g: dict, pins: List[dict], sup: Optional[List[Any]] = None, del_pts: Optional[List[dict]] = None) -> dict:
    rng = _Rng(1)
    sup = sup or []
    del_pts = del_pts or []
    areas = sorted(s["area"] for s in segs)
    med_area = areas[len(areas) >> 1] if areas else 1.0
    typical = math.sqrt(med_area)
    near = max(30.0, 2.0 * g["inset"], 0.12 * typical)
    sup_r = max(30.0, min(120.0, 0.08 * typical))
    med_need = max(3, gcp_need(med_area, g))
    if g["apartMode"] == "off" or (g["apartMode"] == "fixed" and g["apart"] <= 0.0):
        apart = 0.0
    elif g["apartMode"] == "fixed":
        apart = max(near, min(g["apart"], 0.45 * typical))
    else:
        apart = max(near, min(0.4 * typical, 0.5 * math.sqrt(med_area / med_need)))

    bbs = [bbox(s["core"]) for s in segs]
    has_nb = [len(segs) > 1 and any(j != i and bb_touch(bbs[i], bbs[j], 1.0) for j in range(len(segs)))
              for i in range(len(segs))]
    geo = [block_shape(s, g, has_nb[i]) for i, s in enumerate(segs)]

    def block_apart(i: int, need: int) -> float:
        if apart <= 0.0:
            return 0.0
        return min(apart, max(near / 2.0, min(0.55 * math.sqrt(geo[i]["A"] / max(1, need)), 0.85 * geo[i]["W"])))

    r_max = 1.6 * math.sqrt(2.0 / (3.0 * math.sqrt(3.0) * g["density"])) * 1000.0 if g["density"] > 0.0 else math.inf
    sup_items = [{"p": q, "kind": None} if isinstance(q, list) else q for q in sup]

    def free(p: Point, kind: Optional[str] = None) -> bool:
        return not any((not q.get("kind") or not kind or q.get("kind") == kind)
                       and math.hypot(p[0] - q["p"][0], p[1] - q["p"][1]) < sup_r for q in sup_items)

    def in_fly(p, s):
        return in_poly(p, s["fly"]) or boundary_dist(p, s["fly"]) < 0.05

    def members(p: Point) -> List[int]:
        if g["shared"]:
            return [i for i, s in enumerate(segs) if in_fly(p, s)]
        return [i for i, s in enumerate(segs) if in_poly(p, s["core"]) and boundary_dist(p, s["core"]) >= geo[i]["insC"] - 1e-6]

    def ok_site(p: Point, ins: float = g["inset"], kind: Optional[str] = None) -> bool:
        return in_poly(p, P) and boundary_dist(p, P) >= ins - 1e-6 and free(p, kind)

    picked: List[dict] = []
    gcps_of: List[List[Point]] = [[] for _ in segs]

    def take(p: Point, m: List[int], kind: str, pinned: Any) -> None:
        picked.append({"p": p, "m": m, "kind": kind, "pinned": pinned, "gone": False})
        if kind == "gcp":
            for idx in m:
                gcps_of[idx].append(p)

    def d2(a, b):
        return (a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2

    # 1. Manual GCPs
    for pin in pins:
        if pin["kind"] == "gcp":
            m = [i for i, s in enumerate(segs) if (in_fly(pin["p"], s) if g["shared"] else in_poly(pin["p"], s["core"]))]
            take(pin["p"], m, "gcp", pin.get("id") or True)

    # 2. Shared GCPs on common edges & junctions
    edges, sites = shared_sites(P, segs, g, near, geo)
    cand = []
    for s in sites:
        if not ok_site(s["p"], s["ins"], "gcp"):
            continue
        if any(k["kind"] == "gcp" and k["pinned"] and d2(k["p"], s["p"]) < (near / 3.0) ** 2 for k in picked):
            continue
        m = members(s["p"])
        if m:
            cand.append({**s, "m": m})
    cand.sort(key=lambda c: (len(c["m"]), 1 if c["junction"] else 0), reverse=True)
    for n, c in enumerate(cand):
        c["n"] = n

    def gcp_pts():
        return [k for k in picked if k["kind"] == "gcp"]

    def crowded(p):
        return any((not k["pinned"]) and d2(k["p"], p) < apart * apart - 1e-6 for k in gcp_pts())

    def serves(k, e_idx):
        return edges[e_idx]["i"] in k["m"] and edges[e_idx]["j"] in k["m"]

    for s in cand:
        if not apart or not crowded(s["p"]):
            take(s["p"], s["m"], "gcp", False)
            continue
        for e_idx, _ in s["on"]:
            E = edges[e_idx]
            later = [c["p"] for c in cand if c["n"] > s["n"] and any(o[0] == e_idx for o in c["on"])]
            if sum(1 for k in gcp_pts() if serves(k, e_idx)) + len(later) >= E["k"]:
                continue
            others = [k["p"] for k in gcp_pts()] + later
            best = None
            bd = apart * apart - 1e-6
            step = max(2.0, (E["s1"] - E["s0"]) / 60.0)
            t = E["s0"]
            while t <= E["s1"] + 1e-6:
                p = point_at(E["C"], min(t, E["s1"]))[0]
                d = min((d2(p, q) for q in others), default=math.inf)
                if d > bd and ok_site(p, E["ins"], "gcp"):
                    bd = d
                    best = p
                t += step
            if best is None:
                continue
            m = members(best)
            if E["i"] in m and E["j"] in m:
                take(best, m, "gcp", False)

    # 3. Own GCPs
    def valid_own(i: int, p: Point) -> bool:
        return (in_poly(p, geo[i]["core"])
                and ok_site(p, geo[i]["ins"], "gcp")
                and (g["shared"] or boundary_dist(p, geo[i]["core"]) >= geo[i]["insC"] - 1e-6))

    def corner_floor(i: int) -> float:
        core, S = geo[i]["core"], geo[i]["S"]
        valid_s = [x for x in S if valid_own(i, x)]
        if not valid_s:
            return 0.0
        worst = 0.0
        for v in core[0]:
            lo = min(valid_s, key=lambda x: d2(v, x))
            hi = v
            for _ in range(12):
                m_pt = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]
                if valid_own(i, m_pt):
                    lo = m_pt
                else:
                    hi = m_pt
            worst = max(worst, math.sqrt(d2(v, lo)))
        return worst

    def to_valid(i: int, p: Point, taken: List[Point], strict: bool = False, ap: float = apart) -> Optional[Point]:
        base_sep = min(near / 2.0, 0.25 * geo[i]["W"])
        seps = []
        if ap > base_sep + 1e-6:
            seps.append(ap)
        seps.append(base_sep)
        if not strict and 0.1 * geo[i]["W"] < base_sep - 1e-6:
            seps.append(0.1 * geo[i]["W"])
        for sep in seps:
            sep2 = sep * sep

            def fine(q):
                return valid_own(i, q) and not any(d2(t_pt, q) < sep2 for t_pt in taken)
            if fine(p):
                return p
            best = None
            bd = math.inf
            for x in geo[i]["S"]:
                d = d2(x, p)
                if d < bd and fine(x):
                    bd = d
                    best = x
            if best is not None and (sep != ap or bd < (0.35 * geo[i]["W"]) ** 2):
                return best[:]
        return None

    def center_anchor(i: int, F: List[Point], ap: float) -> Optional[Point]:
        """Shape-dependent interior anchor GCP: active on compact blocks (aspect <= 2.5), skipped on
        narrow/elongated blocks where an interior point would crowd the perimeter side points."""
        if geo[i]["aspect"] > CENTER_ANCHOR_MAX_ASPECT:
            return None
        core, S, c, h, W = geo[i]["core"], geo[i]["S"], geo[i]["c"], geo[i]["h"], geo[i]["W"]
        taken = [k["p"] for k in picked if k["kind"] == "gcp"] if g["shared"] else F[:]

        def clearance(x: Point) -> float:
            d = boundary_dist(x, core)
            for p in taken:
                d = min(d, 0.75 * math.sqrt(d2(x, p)))
            return d

        def score(x: Point) -> float:
            if not valid_own(i, x):
                return -1.0
            return clearance(x) - 0.15 * math.sqrt(d2(x, c))

        best = None
        bs = -math.inf
        for x in S + [c]:
            v = score(x)
            if v > bs and valid_own(i, x):
                bs = v
                best = x
        if best is None or clearance(best) < min(geo[i]["insC"], 0.15 * W):
            return None
        if any(math.sqrt(d2(p, best)) < max(0.3 * W, min(ap * 0.8, 0.45 * W)) for p in F):
            return None
        st = h / 3.0
        while st > h / 27.0:
            moved = True
            while moved:
                moved = False
                for ox, oy in ((st, 0.0), (-st, 0.0), (0.0, st), (0.0, -st), (st, st), (st, -st), (-st, st), (-st, -st)):
                    x = [best[0] + ox, best[1] + oy]
                    v = score(x)
                    if v > bs + 1e-9 and valid_own(i, x):
                        bs = v
                        best = x
                        moved = True
            st /= 3.0
        return best[:]

    def push_out(i: int, p: Point) -> Point:
        c, f, core, W, ins = geo[i]["c"], geo[i]["f"], geo[i]["core"], geo[i]["W"], geo[i]["ins"]
        dx, dy = p[0] - c[0], p[1] - c[1]
        L = math.hypot(dx, dy)
        if L < 1e-6 * W + 0.5:
            return p

        def at(t):
            return [c[0] + dx * t, c[1] + dy * t]

        def ok(t):
            return (lambda q: in_poly(q, core) and boundary_dist(q, core) >= f - 1e-6 and ok_site(q, ins, "gcp"))(at(t))
        step = max(1.0, 0.01 * W) / L
        t = 1.0
        if not ok(t):
            while t > step and not ok(t):
                t -= step
            return at(t) if ok(t) else p
        while t < 100.0 and ok(t + step):
            t += step
        return p if 1.0 / t < 0.3 else at(t)

    def layout(i: int, F: List[Point], k: int, strict: bool = False, ap: float = apart) -> List[Point]:
        S, c = geo[i]["S"], geo[i]["c"]
        own: List[Point] = []
        for _ in range(k):
            ref = F + own if (F or own) else [c]
            best = max(S, key=lambda x: min(d2(x, p) for p in ref))
            own.append(best[:])
        for _ in range(16):
            groups: List[List[Point]] = [[] for _ in own]
            for x in S:
                bi = -1
                bd = math.inf
                for p in F:
                    d = d2(x, p)
                    if d < bd:
                        bd = d
                for j, p in enumerate(own):
                    d = d2(x, p)
                    if d < bd:
                        bd = d
                        bi = j
                if bi >= 0:
                    groups[bi].append(x)
            moved = 0.0
            new_own: List[Point] = []
            for j, p in enumerate(own):
                if not groups[j]:
                    new_own.append(p)
                else:
                    m_c = mec(groups[j], rng)
                    moved += math.hypot(m_c[0] - p[0], m_c[1] - p[1])
                    new_own.append([m_c[0], m_c[1]])
            own = new_own
            if moved < 0.5:
                break
        out: List[Point] = []
        taken = [k_pt["p"] for k_pt in picked if k_pt["kind"] == "gcp"] if g["shared"] else F[:]
        for p in own:
            q = to_valid(i, push_out(i, p), taken + out, strict, ap)
            if q is not None:
                out.append(q)
        return out

    def assess(i: int, G: List[Point]) -> dict:
        S = geo[i]["S"]
        # No points yet -> infinite reach (matches engine.js, where min over an empty set is Infinity)
        R2 = max((min((d2(x, p) for p in G), default=math.inf) for x in S), default=0.0)
        R = math.sqrt(R2)
        gap = R
        H = hull(G) if len(G) >= 3 else G
        if len(H) >= 3:
            gap = 0.0
            for x in S:
                if not in_ring(x, H):
                    gap = max(gap, boundary_dist(x, [H]))
        elif len(H) == 2:
            gap = max((math.sqrt(seg_dist2(x, H[0], H[1])) for x in S), default=0.0)
        return {"R": R, "gap": gap}

    def settle(i: int, F: List[Point], own: List[Point], ap: float = apart) -> List[Point]:
        core, S, f, h = geo[i]["core"], geo[i]["S"], geo[i]["f"], geo[i]["h"]
        if not own:
            return own
        others = [k["p"] for k in picked if k["kind"] == "gcp"] if g["shared"] else []

        def on_rim(p):
            return boundary_dist(p, core) <= f + h + 1.0
        rim = [x for x in S if f - 1e-6 <= boundary_dist(x, core) <= f + 1.5 * h]

        def sep_from(q, lst):
            return min((math.sqrt(d2(p, q)) for p in lst), default=math.inf)

        def rate(G: List[Point]) -> Tuple[float, float, float]:
            a = assess(i, G)
            H = hull(G) if len(G) >= 3 else None
            return (a["gap"], a["R"], abs(ring_area(H)) if H else 0.0)

        def better(a, b):
            return a[0] < b[0] - 1.0 or (a[0] <= b[0] + 1.0 and a[2] > b[2] * 1.01)
        cur = [p[:] for p in own]
        now = rate(F + cur)
        r_ok = max(r_max, now[1])
        for _ in range(3):
            moved = False
            for j in range(len(cur)):
                if not on_rim(cur[j]):
                    continue
                rest = others + F + [cur[k] for k in range(len(cur)) if k != j]
                need_sep = min(ap if ap > 0.0 else near / 2.0, sep_from(cur[j], rest))
                for x in rim:
                    if not valid_own(i, x) or sep_from(x, rest) < need_sep - 1e-6:
                        continue
                    G = cur[:]
                    G[j] = x[:]
                    r = rate(F + G)
                    if r[1] <= r_ok + 1e-6 and better(r, now):
                        cur, now, moved = G, r, True
            if not moved:
                break
        return cur

    for i, s in enumerate(segs):
        F = gcps_of[i][:]
        need = gcp_need(s["area"], g)
        if need == 0 and not F:
            continue
        ap = block_apart(i, need)
        floor = corner_floor(i)
        pad_f = max(15.0, 0.15 * geo[i]["W"])
        gap_lim = max(OPEN_SIDE * geo[i]["W"], floor + pad_f)
        r_lim = max(r_max, floor + pad_f)

        def done(G: List[Point]) -> bool:
            if len(G) < need:
                return False
            if not G:
                return True
            a = assess(i, G)
            return a["gap"] <= gap_lim + 1e-6 and a["R"] <= r_lim + 1e-6

        if done(F):
            continue
        k0 = max(1, need - len(F))

        def place_k(k: int, strict: bool) -> List[Point]:
            plain = settle(i, F, layout(i, F, k, strict, ap), ap)
            if g["centerGcp"] and len(F) + k >= 4 and k >= 1:
                anchor = center_anchor(i, F, ap)
                if anchor is not None:
                    anchored = [anchor] if k == 1 else [anchor] + settle(i, F + [anchor], layout(i, F + [anchor], k - 1, strict, ap), ap)
                    if len(anchored) == k:
                        am = assess(i, F + anchored)
                        pm = assess(i, F + plain)
                        if am["gap"] <= max(gap_lim + 1e-6, pm["gap"] + 5.0):
                            return anchored
            return plain

        best_own = place_k(k0, False)
        best_m = assess(i, F + best_own)
        if not done(F + best_own) and len(best_own) >= k0:
            for k in range(k0 + 1, k0 + 7):
                cand_own = place_k(k, True)
                if len(cand_own) < k:
                    break
                m = assess(i, F + cand_own)
                improved_gap = best_m["gap"] > gap_lim + 1e-6 and m["gap"] < best_m["gap"] * 0.92
                improved_r = best_m["R"] > r_lim + 1e-6 and m["R"] < best_m["R"] * 0.92
                if not improved_gap and not improved_r:
                    break
                best_own, best_m = cand_own, m
                if done(F + best_own):
                    break
        for p in best_own:
            take(p, members(p), "gcp", False)

    # 4. QC points
    qc_in = [0] * len(segs)
    for pin in pins:
        if pin["kind"] == "qc":
            idx = next((i for i, s in enumerate(segs) if in_poly(pin["p"], s["core"])), -1)
            take(pin["p"], [idx] if idx >= 0 else [], "qc", pin.get("id") or True)
            if idx >= 0:
                qc_in[idx] += 1

    gcp_all = [k["p"] for k in picked if k["kind"] == "gcp"]

    def qc_pts():
        return [k["p"] for k in picked if k["kind"] == "qc"]

    spots = []
    for i, s in enumerate(segs):
        n_g = len(gcps_of[i])
        need = max(
            g["minQc"],
            _round_js(n_g / g["qcRatio"]) if g["qcRatio"] > 0.0 else 0,
            int(math.ceil(g["qcDensity"] * s["area"] / 1e6 - 1e-9)),
        )
        core, S, h, A = geo[i]["core"], geo[i]["S"], geo[i]["h"], geo[i]["A"]
        G = gcps_of[i]
        H = hull(G) if len(G) >= 3 else None
        frame = [H] if (H and len(H) >= 3 and abs(ring_area(H)) > 0.12 * A) else None
        edge_min = geo[i]["insC"]

        def make_clear(frame_val: Optional[Polygon], emin_val: float, core_val: Polygon, ins_val: float) -> Callable[[Point], float]:
            def clear(x: Point) -> float:
                if not in_poly(x, core_val) or not ok_site(x, ins_val, "qc"):
                    return -1.0
                e = boundary_dist(x, core_val)
                if e < emin_val - 1e-6:
                    return -1.0
                d = 1.5 * e
                if frame_val is not None:
                    if not in_poly(x, frame_val):
                        return -1.0
                    d = min(d, 2.0 * boundary_dist(x, frame_val))
                for p in gcp_all:
                    d = min(d, math.sqrt(d2(x, p)))
                return d
            return clear

        top = -1.0
        clear_fn = make_clear(frame, edge_min, core, geo[i]["ins"])
        for p_idx in range(3):
            if top >= 0.0:
                break
            cur_frame = None if p_idx >= 1 else frame
            cur_emin = geo[i]["ins"] if p_idx == 2 else edge_min
            clear_fn = make_clear(cur_frame, cur_emin, core, geo[i]["ins"])
            top = max((clear_fn(x) for x in S), default=-1.0)
        spots.append({"need": need, "S": S, "h": h, "clear": clear_fn, "top": top, "cap": 0.75 * math.sqrt(A / max(1, need))})

    def qc_spot(sp: dict, Q: List[Point]) -> Optional[Point]:
        if sp["top"] < 0.0:
            return None

        def score(x: Point) -> float:
            c_val = sp["clear"](x)
            if c_val < 0.0 or c_val < 0.6 * sp["top"] - 1e-9:
                return -1.0
            q_val = sp["cap"]
            for p in Q:
                q_val = min(q_val, math.sqrt(d2(x, p)))
            return q_val + 0.25 * c_val

        best = None
        bs = -1.0
        for x in sp["S"]:
            v = score(x)
            if v > bs:
                bs = v
                best = x
        if best is None:
            return None
        st = sp["h"] / 3.0
        while st > sp["h"] / 30.0:
            moved = True
            while moved:
                moved = False
                for ox, oy in ((st, 0.0), (-st, 0.0), (0.0, st), (0.0, -st), (st, st), (st, -st), (-st, st), (-st, -st)):
                    x = [best[0] + ox, best[1] + oy]
                    v = score(x)
                    if v > bs + 1e-9:
                        bs = v
                        best = x
                        moved = True
            st /= 3.0
        return best[:]

    for i, sp in enumerate(spots):
        for _ in range(qc_in[i], sp["need"]):
            x = qc_spot(sp, qc_pts())
            if x is None:
                break
            take(x, [i], "qc", False)

    auto_qc = [k for k in picked if k["kind"] == "qc" and not k["pinned"] and len(k["m"]) == 1]
    for _ in range(2):
        for k in auto_qc:
            x = qc_spot(spots[k["m"][0]], [o["p"] for o in picked if o["kind"] == "qc" and o is not k])
            if x is not None:
                k["p"] = x

    # 5. Removals
    removed = [{"gcp": 0, "qc": 0} for _ in segs]
    for d in del_pts:
        bi = -1
        bd = sup_r * sup_r
        for j, k in enumerate(picked):
            if not k["pinned"] and not k["gone"] and (not d.get("kind") or k["kind"] == d["kind"]):
                qd = d2(k["p"], d["p"])
                if qd < bd:
                    bd = qd
                    bi = j
        if bi < 0:
            continue
        k = picked[bi]
        k["gone"] = True
        for idx in k["m"]:
            removed[idx][k["kind"]] += 1
        if k["kind"] == "gcp":
            for idx in k["m"]:
                gcps_of[idx] = [p for p in gcps_of[idx] if p is not k["p"]]

    short = [max(0, gcp_need(s["area"], g) - len(gcps_of[i])) for i, s in enumerate(segs)]
    return {"points": [k for k in picked if not k["gone"]], "short": short, "removed": removed}


def place_bases(seg_pts: List[List[Point]], rng_m: float) -> List[dict]:
    rng = _Rng(1)
    left = set(range(len(seg_pts)))
    bases: List[dict] = []
    all_pts = [p for ps in seg_pts for p in ps]
    na = max(1, len(all_pts))
    mid = [sum(p[0] for p in all_pts) / na, sum(p[1] for p in all_pts) / na]
    ctr = [[sum(p[0] for p in ps) / len(ps), sum(p[1] for p in ps) / len(ps)] for ps in seg_pts]
    while left:
        s0 = max(left, key=lambda i: math.hypot(ctr[i][0] - mid[0], ctr[i][1] - mid[1]))
        group = [s0]
        left.remove(s0)
        circle = mec(seg_pts[s0], rng)
        while True:
            bi = -1
            bc = None
            for i in left:
                if math.hypot(ctr[i][0] - circle[0], ctr[i][1] - circle[1]) > 2.0 * rng_m:
                    continue
                c = mec([pt for g_idx in group for pt in seg_pts[g_idx]] + seg_pts[i], rng)
                if c[2] <= rng_m and (bc is None or c[2] < bc[2]):
                    bc = c
                    bi = i
            if bi < 0:
                break
            group.append(bi)
            left.remove(bi)
            circle = bc
        bases.append({"p": [circle[0], circle[1]], "r": circle[2], "segs": group, "over": circle[2] > rng_m + 1e-6})
    return bases


# ================================================================================================
# Flight estimation, flight lines & corridor planning
# ================================================================================================
CAMERAS = {
    "p1_35": {"label": "Zenmuse P1, 35 mm", "w": 35.9, "h": 24.0, "f": 35.0, "px": 8192, "interval": 0.7},
    "p1_24": {"label": "Zenmuse P1, 24 mm", "w": 35.9, "h": 24.0, "f": 24.0, "px": 8192, "interval": 0.7},
    "p1_50": {"label": "Zenmuse P1, 50 mm", "w": 35.9, "h": 24.0, "f": 50.0, "px": 8192, "interval": 0.7},
    "m3e": {"label": "Mavic 3 Enterprise", "w": 17.3, "h": 13.0, "f": 12.29, "px": 5280, "interval": 0.7},
    "m4e": {"label": "Matrice 4E, wide", "w": 17.3, "h": 13.0, "f": 12.29, "px": 5280, "interval": 0.5},
    "p4r": {"label": "Phantom 4 RTK", "w": 13.2, "h": 8.8, "f": 8.8, "px": 5472, "interval": 2.0},
}


def camera_of(f: dict) -> dict:
    if f.get("camera") == "custom":
        return {"label": "Custom", "w": float(f["sw"]), "h": float(f["sh"]), "f": float(f["focal"]),
                "px": float(f["px"]), "interval": float(f["interval"])}
    return CAMERAS.get(f.get("camera"), CAMERAS["p1_35"])


def flight_params(f: dict) -> dict:
    cam = camera_of(f)
    alt = max(1.0, float(f.get("alt") or 100.0))
    w = max(0.1, float(cam.get("w") or 35.9))
    h = max(0.1, float(cam.get("h") or 24.0))
    focal = max(0.1, float(cam.get("f") or 35.0))
    px = max(1.0, float(cam.get("px") or 8192.0))
    interval = max(0.01, float(cam.get("interval") or 0.7))
    side = max(0.0, min(99.0, float(f.get("side") or 0.0)))
    front = max(0.0, min(99.0, float(f.get("front") or 0.0)))
    across = alt * w / focal
    along = alt * h / focal
    line_sp = max(0.1, across * (1.0 - side / 100.0))
    shot_sp = max(0.1, along * (1.0 - front / 100.0))
    speed = max(1.0, min(max(1.0, float(f.get("speed") or 15.0)), shot_sp / interval))
    return {"cam": cam, "gsd": alt * w / px / focal * 100.0, "across": across, "along": along,
            "lineSp": line_sp, "shotSp": shot_sp, "speed": speed}


def estimate_flight(Q: Polygon, f: dict, fp: Optional[dict] = None) -> dict:
    fp = fp or flight_params(f)
    mr = min_rect(Q)
    ang = mr["ang"] if mr["w"] >= mr["h"] else mr["ang"] + math.pi / 2.0
    R = rotate_poly(Q, ang)
    b = bbox(R)
    V = b[3] - b[1]
    nl = max(1, int(math.ceil(V / fp["lineSp"] - 1e-9)))
    length = 0.0
    shots = 0
    for j in range(nl):
        v = b[1] + V * (j + 0.5) / nl
        xs = []
        for ring in R:
            n = len(ring)
            k = n - 1
            for i in range(n):
                a, c = ring[k], ring[i]
                if (a[1] > v) != (c[1] > v):
                    xs.append(a[0] + (v - a[1]) * (c[0] - a[0]) / (c[1] - a[1]))
                k = i
        if len(xs) < 2:
            continue
        L = max(xs) - min(xs) + fp["along"]
        length += L
        shots += int(math.ceil(L / fp["shotSp"])) + 1
    length += (nl - 1) * fp["lineSp"]
    sec = length / fp["speed"] + nl * f["turn"] + f["overhead"] * 60.0
    az = (90.0 - ang * R2D) % 180.0
    return {"minutes": sec / 60.0, "lines": nl, "km": length / 1000.0, "photos": shots, "course": az}


def estimate_corridor(L_fly: Ring, f: dict, fp: Optional[dict], width: float) -> dict:
    fp = fp or flight_params(f)
    passes = max(1, int(math.ceil(width / fp["lineSp"] - 1e-9)))
    ln = line_length(L_fly) + fp["along"]
    total = passes * ln + (passes - 1) * fp["lineSp"]
    sec = total / fp["speed"] + passes * f["turn"] + f["overhead"] * 60.0
    a, b = L_fly[0], L_fly[-1]
    az = (math.atan2(b[0] - a[0], b[1] - a[1]) * R2D) % 180.0
    return {"minutes": sec / 60.0, "lines": passes, "km": total / 1000.0,
            "photos": passes * (int(math.ceil(ln / fp["shotSp"])) + 1), "course": az}


def corridor_lines(line_ll: Ring, width: float, q: Optional[dict] = None) -> List[Ring]:
    q = {**DEFAULTS, **(q or {})}
    fp = flight_params(q)
    fr = local_frame(line_ll[0][0], line_ll[0][1])
    L = [fr.fwd(p[0], p[1]) for p in line_ll]
    passes = max(1, int(math.ceil(width / fp["lineSp"] - 1e-9)))
    out = []
    for j in range(passes):
        d = (j + 0.5) * width / passes - width / 2.0
        P = [fr.inv(p[0], p[1]) for p in offset_line(L, d)]
        out.append(list(reversed(P)) if (j % 2) else P)
    return out


def flight_lines(fly_ll: Polygon, q: Optional[dict] = None) -> List[Ring]:
    q = {**DEFAULTS, **(q or {})}
    fp = flight_params(q)
    fr = part_frame(fly_ll)
    Q = [[fr.fwd(p[0], p[1]) for p in r] for r in fly_ll]
    mr = min_rect(Q)
    ang = mr["ang"] if mr["w"] >= mr["h"] else mr["ang"] + math.pi / 2.0
    R = rotate_poly(Q, ang)
    b = bbox(R)
    V = b[3] - b[1]
    nl = max(1, int(math.ceil(V / fp["lineSp"] - 1e-9)))
    out = []
    for j in range(nl):
        v = b[1] + V * (j + 0.5) / nl
        xs = []
        for ring in R:
            n = len(ring)
            k = n - 1
            for i in range(n):
                a, c = ring[k], ring[i]
                if (a[1] > v) != (c[1] > v):
                    xs.append(a[0] + (v - a[1]) * (c[0] - a[0]) / (c[1] - a[1]))
                k = i
        if len(xs) < 2:
            continue
        u0, u1 = min(xs), max(xs)
        ends = (u1, u0) if (j % 2) else (u0, u1)
        out.append([fr.inv(*unrotate_pt([u, v], ang)) for u in ends])
    return out


def plan_corridor(L: Ring, c: dict) -> dict:
    total = line_length(L)
    h = c["width"] / 2.0
    half = c["overlap"] / 2.0
    n = max(1, int(math.ceil((total + 2.0 * h) / c["maxLen"] - 1e-9)))
    for _ in range(50):
        piece = total / n
        longest = piece + (2.0 * h if n == 1 else (h + half if n == 2 else 2.0 * half))
        if longest <= c["maxLen"] * 1.0001:
            break
        n += 1
    segs: List[dict] = []
    step = total / n
    for k in range(n):
        s0, s1 = k * step, (k + 1) * step
        sub = sub_line(L, s0, s1)
        if not sub:
            continue
        core = buffer_line(sub, h, h if k == 0 else 0.0, h if k == n - 1 else 0.0)
        fly_line = sub_line(L, max(0.0, s0 - half), min(total, s1 + half)) or sub
        fly = buffer_line(fly_line, h, h if k == 0 else 0.0, h if k == n - 1 else 0.0)
        caps = (h if k == 0 else 0.0) + (h if k == n - 1 else 0.0)
        segs.append({
            "core": core,
            "fly": fly or core,
            "area": poly_area(core),
            "flyArea": poly_area(fly or core),
            "s0": s0,
            "s1": s1,
            "line": sub,
            "flyLine": fly_line,
            "len": s1 - s0 + caps,
        })
    pts = []
    off = max(0.0, h - c["inset"])
    n_g = max(2, int(math.ceil(total / c["spacing"] - 1e-9)) + 1)
    for j in range(n_g):
        s_val = min(total, j * total / (n_g - 1))
        qp, qdir = point_at(L, s_val)
        sg = -1.0 if (j % 2) else 1.0
        pts.append({"s": s_val, "p": [qp[0] - qdir[1] * off * sg, qp[1] + qdir[0] * off * sg]})
    acc = 0.0
    for i in range(1, len(L) - 1):
        acc += math.hypot(L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1])
        d1 = [L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1]]
        d2 = [L[i + 1][0] - L[i][0], L[i + 1][1] - L[i][1]]
        turn = abs(math.atan2(d1[0] * d2[1] - d1[1] * d2[0], d1[0] * d2[0] + d1[1] * d2[1]))
        if turn < c["bend"] * D2R:
            continue
        near_pts = [q for q in pts if abs(q["s"] - acc) < c["spacing"] / 3.0]
        if near_pts:
            near_pt = min(near_pts, key=lambda q: abs(q["s"] - acc))
            near_pt["s"] = acc
            near_pt["p"] = L[i][:]
        else:
            pts.append({"s": acc, "p": L[i][:]})
    pts.sort(key=lambda x: x["s"])

    def member(q: dict) -> List[int]:
        if c["shared"]:
            return [i for i, sg in enumerate(segs) if sg["s0"] - half - 1e-6 <= q["s"] <= sg["s1"] + half + 1e-6]
        return [i for i, sg in enumerate(segs)
                if (i == 0 or q["s"] >= sg["s0"] + c["inset"])
                and (i == n - 1 or q["s"] <= sg["s1"] - c["inset"])
                and sg["s0"] - 1e-6 <= q["s"] <= sg["s1"] + 1e-6]

    picked = []
    for q in pts:
        m = member(q)
        if m:
            picked.append({"p": q["p"], "s": q["s"], "m": m, "kind": "gcp"})
    if c["shared"]:
        for k in range(1, n):
            s_val = k * step
            if not any(abs(q["s"] - s_val) < c["spacing"] / 4.0 for q in picked):
                picked.append({"p": point_at(L, s_val)[0], "s": s_val, "m": [k - 1, k], "kind": "gcp"})
    for i, sg in enumerate(segs):
        have = sum(1 for q in picked if q["kind"] == "gcp" and i in q["m"])
        lo = sg["s0"] if (c["shared"] or i == 0) else min(0.5 * (sg["s0"] + sg["s1"]), sg["s0"] + c["inset"])
        hi = sg["s1"] if (c["shared"] or i == n - 1) else max(0.5 * (sg["s0"] + sg["s1"]), sg["s1"] - c["inset"])
        for _ in range(50):
            if have >= c["minGcp"]:
                break
            ss = sorted([q["s"] for q in picked if q["kind"] == "gcp" and i in q["m"]] + [lo, hi])
            gap = -1.0
            at = 0.5 * (lo + hi)
            for k in range(1, len(ss)):
                if ss[k] - ss[k - 1] > gap:
                    gap = ss[k] - ss[k - 1]
                    at = 0.5 * (ss[k] + ss[k - 1])
            if gap < 1e-3 and have > 0:
                break
            qp, qdir = point_at(L, at)
            sgn = -1.0 if (have % 2) else 1.0
            picked.append({"p": [qp[0] - qdir[1] * off * sgn, qp[1] + qdir[0] * off * sgn], "s": at, "m": [i], "kind": "gcp"})
            have += 1
    for i, sg in enumerate(segs):
        n_gcp = sum(1 for q in picked if q["kind"] == "gcp" and i in q["m"])
        need_qc = max(
            c["minQc"],
            _round_js(n_gcp / c["qcRatio"]) if c["qcRatio"] > 0.0 else 0,
            int(math.ceil((c.get("qcDensity") or 0.0) * sg["area"] / 1e6 - 1e-9)),
        )
        for _ in range(need_qc):
            ss = sorted([q["s"] for q in picked if i in q["m"]] + [sg["s0"], sg["s1"]])
            gap = 0.0
            at = 0.5 * (sg["s0"] + sg["s1"])
            for k in range(1, len(ss)):
                if ss[k] - ss[k - 1] > gap:
                    gap = ss[k] - ss[k - 1]
                    at = 0.5 * (ss[k] + ss[k - 1])
            picked.append({"p": point_at(L, at)[0], "s": at, "m": [i], "kind": "qc"})
    return {"segs": segs, "points": [{"p": q["p"], "m": q["m"], "kind": q["kind"], "pinned": False} for q in picked]}


# ================================================================================================
# Regularize & Top-level planning
# ================================================================================================
DEFAULTS: Dict[str, Any] = {
    "area": 0.8, "mode": "target", "maxLen": 2000.0, "overlap": 20.0, "offcut": 30.0,
    "angleMode": "auto", "angle": 0.0, "zones": True, "align": True, "regular": False, "regTol": 100.0,
    "density": 0.0, "minGcp": 3, "minQc": 1, "qcRatio": 5, "qcDensity": 0.0, "inset": 60.0,
    "shared": True, "sharedPerEdge": 2, "gcpApartMode": "auto", "gcpApart": 500.0, "centerGcp": True,
    "corridorWidth": 100.0, "gcpSpacing": 400.0, "bend": 25.0,
    "bases": True, "baseRange": 2.0,
    "camera": "p1_35", "alt": 100.0, "front": 80.0, "side": 70.0, "speed": 15.0, "turn": 6.0, "overhead": 2.5,
    "sw": 35.9, "sh": 24.0, "focal": 35.0, "px": 8192.0, "interval": 0.7,
}


def part_frame(rings: Polygon):
    r = rings[0]
    lon_ref = r[0][0]
    x0, x1 = math.inf, -math.inf
    y0, y1 = math.inf, -math.inf
    for p in r:
        d = ((p[0] - lon_ref + 180.0) % 360.0) - 180.0
        x = lon_ref + d
        if x < x0:
            x0 = x
        if x > x1:
            x1 = x
        if p[1] < y0:
            y0 = p[1]
        if p[1] > y1:
            y1 = p[1]
    lon0 = ((0.5 * (x0 + x1) + 180.0) % 360.0) - 180.0
    return local_frame(lon0, 0.5 * (y0 + y1))


def options_of(q: dict) -> Tuple[dict, dict]:
    o = {
        "T": max(0.001, float(q["area"])) * 1e6,
        "mode": q["mode"] if q["mode"] in COUNT else "min",
        "maxLen": max(50.0, float(q["maxLen"])),
        "overlap": max(0.0, float(q["overlap"])),
        "offcut": max(0.0, min(1.0, float(q["offcut"]) / 100.0)),
        "zones": bool(q["zones"]),
        "align": q.get("align") is not False,
        "angle": ((90.0 - float(q["angle"] or 0.0)) % 180.0) * D2R if q["angleMode"] == "fixed" else None,
    }
    apart_val = max(0.0, float(q.get("gcpApart") or 0.0))
    apart_mode = "off" if apart_val == 0.0 else ("fixed" if q.get("gcpApartMode") == "fixed" else "auto")
    g = {
        "density": max(0.0, float(q["density"])),
        "minGcp": max(0, _round_js(float(q["minGcp"]))),
        "minQc": max(0, _round_js(float(q["minQc"]))),
        "qcDensity": max(0.0, float(q.get("qcDensity") or 0.0)),
        "inset": max(0.0, float(q["inset"])),
        "shared": bool(q["shared"]),
        "overlap": o["overlap"],
        "qcRatio": max(0.0, float(q.get("qcRatio") or 0.0)),
        "apart": apart_val,
        "apartMode": apart_mode,
        "centerGcp": q.get("centerGcp") is not False,
        "perEdge": max(0, min(9, _round_js(float(2 if q.get("sharedPerEdge") is None else q["sharedPerEdge"])))),
    }
    return o, g


def simplify_out(ring: Ring, tol: float) -> Ring:
    r = [p[:] for p in ring]

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def off(p, a, b):
        return (abs(cr(a, b, p)) / math.hypot(b[0] - a[0], b[1] - a[1])) if math.hypot(b[0] - a[0], b[1] - a[1]) else math.hypot(p[0] - a[0], p[1] - a[1])

    def ok(tri: Ring, used: set, fresh: List[Tuple[Point, Point]]) -> bool:
        n = len(r)
        tx0 = min(pt[0] for pt in tri)
        tx1 = max(pt[0] for pt in tri)
        ty0 = min(pt[1] for pt in tri)
        ty1 = max(pt[1] for pt in tri)
        for k in range(n):
            if k in used:
                continue
            p = r[k]
            if tx0 <= p[0] <= tx1 and ty0 <= p[1] <= ty1 and in_ring(p, tri):
                return False
        for k in range(n):
            k2 = (k + 1) % n
            if k in used or k2 in used:
                continue
            p, q = r[k], r[k2]
            ex0, ex1 = min(p[0], q[0]), max(p[0], q[0])
            ey0, ey1 = min(p[1], q[1]), max(p[1], q[1])
            for a, b in fresh:
                if max(a[0], b[0]) < ex0 or min(a[0], b[0]) > ex1 or max(a[1], b[1]) < ey0 or min(a[1], b[1]) > ey1:
                    continue
                if seg_x(a, b, p, q) is not None:
                    return False
        return True

    for _ in range(20000):
        n = len(r)
        if n <= 3:
            break
        cand = []
        for i in range(n):
            ia, ib, ic = (i - 1 + n) % n, (i + 1) % n, (i + 2) % n
            a, v, b, c = r[ia], r[i], r[ib], r[ic]
            if cr(a, v, b) <= 0.0:
                dev = off(v, a, b)
                if dev <= tol:
                    cand.append({"dev": dev, "i": i, "X": None, "tri": [a, v, b], "used": {ia, i, ib}, "fresh": [(a, b)], "drop": (i,)})
            elif n > 4 and cr(v, b, c) > 0.0:
                d1 = (v[0] - a[0], v[1] - a[1])
                d2 = (b[0] - c[0], b[1] - c[1])
                w = (b[0] - v[0], b[1] - v[1])
                den = d1[0] * d2[1] - d1[1] * d2[0]
                if abs(den) < 1e-12:
                    continue
                t = (w[0] * d2[1] - w[1] * d2[0]) / den
                u = (w[0] * d1[1] - w[1] * d1[0]) / den
                if not (t > 0.0 and u > 0.0):
                    continue
                X = [v[0] + t * d1[0], v[1] + t * d1[1]]
                dev = off(X, v, b)
                if dev <= tol:
                    cand.append({"dev": dev, "i": i, "X": X, "tri": [v, X, b], "used": {ia, i, ib, ic}, "fresh": [(a, X), (X, c)], "drop": (i, ib)})
        cand.sort(key=lambda o: o["dev"])
        op = next((o for o in cand if ok(o["tri"], o["used"], o["fresh"])), None)
        if op is None:
            break
        if op["X"] is not None:
            r[op["i"]] = op["X"]
            r.pop(op["drop"][1])
        else:
            r.pop(op["i"])
    return r


def regularize(P: Polygon, tol: float, rect_gain: float = 0.06) -> Optional[dict]:
    outer = simplify_out(P[0], max(1.0, tol))
    S = normalize([outer] + [h for h in P[1:] if all(in_ring(p, outer) for p in h)])
    if not S:
        return None
    mr = min_rect(S)
    if mr["area"] <= poly_area([P[0]]) * (1.0 + rect_gain):
        b = bbox(rotate_poly(S, mr["ang"]))
        r = unrotate_poly([[[b[0], b[1]], [b[2], b[1]], [b[2], b[3]], [b[0], b[3]]]], mr["ang"])[0]
        far = 0.0
        for i in range(4):
            a, c = r[i], r[(i + 1) % 4]
            for step in range(33):
                t = step / 32.0
                far = max(far, boundary_dist([a[0] + t * (c[0] - a[0]), a[1] + t * (c[1] - a[1])], [S[0]]))
        if far <= max(1.0, tol) + 1e-6:
            return {"P": normalize([r] + S[1:]), "how": "rectangle"}
    return {"P": S, "how": "simplified"} if len(S[0]) < len(P[0]) else None


def self_crosses(P: Polygon) -> bool:
    """True when two non-adjacent edges of the polygon's rings properly cross (bowtie / figure-eight).

    Mirrors ``selfCrosses`` in engine.js; an x-sweep keeps ordinary AOIs fast.
    """
    edges = []
    for ri, r in enumerate(P):
        n = len(r)
        for k in range(n):
            a, b = r[k], r[(k + 1) % n]
            edges.append((min(a[0], b[0]), max(a[0], b[0]), ri, k, n, a, b))
    edges.sort(key=lambda e: e[0])

    def orient(p, q, s):
        return (q[0] - p[0]) * (s[1] - p[1]) - (q[1] - p[1]) * (s[0] - p[0])

    active = []
    for e in edges:
        x0, _x1, ri, k, n, a, b = e
        active = [f for f in active if f[1] >= x0]
        ey0, ey1 = min(a[1], b[1]), max(a[1], b[1])
        for f in active:
            _fx0, _fx1, fri, fk, _fn, fa, fb = f
            if fri == ri and (abs(fk - k) == 1 or abs(fk - k) == n - 1):
                continue
            if ey1 < min(fa[1], fb[1]) or max(fa[1], fb[1]) < ey0:
                continue
            d1, d2 = orient(a, b, fa), orient(a, b, fb)
            d3, d4 = orient(fa, fb, a), orient(fa, fb, b)
            if ((d1 > 0 > d2) or (d1 < 0 < d2)) and ((d3 > 0 > d4) or (d3 < 0 < d4)):
                return True
        active.append(e)
    return False


def segment_part(kind: str, rings: Any, q: dict, cancel_check: Optional[Callable[[], bool]] = None) -> dict:
    o, g = options_of(q)
    frame = part_frame([rings] if kind == "line" else rings)
    if kind == "line":
        L = clean_line([frame.fwd(p[0], p[1]) for p in rings], 1e-6)
        if len(L) < 2 or line_length(L) < 1e-3:
            return {"kind": kind, "frame": frame, "L": L, "zones": [], "segs": [], "problem": "route has zero length"}
        c = {
            "width": max(1.0, float(q["corridorWidth"])),
            "maxLen": o["maxLen"],
            "overlap": o["overlap"],
            "spacing": max(20.0, float(q["gcpSpacing"])),
            "inset": max(0.0, min(float(q["inset"]), float(q["corridorWidth"]) / 2.0)),
            "bend": float(q["bend"] or 25.0),
            "shared": bool(q["shared"]),
            "minGcp": g["minGcp"],
            "minQc": g["minQc"],
            "qcRatio": g["qcRatio"],
            "qcDensity": g["qcDensity"],
        }
        r = plan_corridor(L, c)
        return {"kind": kind, "frame": frame, "L": L, "zones": [], "segs": r["segs"], "corridorPoints": r["points"]}
    P = normalize([[frame.fwd(p[0], p[1]) for p in ring] for ring in rings])
    if not P:
        return {"kind": kind, "frame": frame, "P": P, "zones": [], "segs": [], "problem": "not a valid polygon"}
    if self_crosses(P):
        return {"kind": kind, "frame": frame, "P": P, "zones": [], "segs": [], "problem": "outline crosses itself; fix the geometry first (e.g. QGIS Fix geometries)"}
    if poly_area(P) < 1.0:
        return {"kind": kind, "frame": frame, "P": P, "zones": [], "segs": [], "problem": "polygon has no area (under 1 m²)"}
    reg = None
    if q.get("regular"):
        A0 = poly_area(P)
        rg = regularize(P, max(5.0, float(q.get("regTol") or 50.0)))
        if rg is not None and rg["P"]:
            added = poly_area(rg["P"]) - A0
            if added <= 0.5 * A0:
                P = rg["P"]
                reg = {"added": added, "how": rg["how"], "of": A0}
    r = plan_part(P, o, cancel_check=cancel_check)
    return {"kind": kind, "frame": frame, "P": P, "zones": r["zones"], "segs": r["segs"], "reg": reg}


def _safe_name(s: Any) -> str:
    import re
    cleaned = re.sub(r'[<>:"/\\|?*\x00-\x1f]+', "_", str(s or ""))
    cleaned = re.sub(r"\s+", " ", cleaned).strip()[:100].rstrip(". ")
    return cleaned


def _pad(n: int, w: int) -> str:
    return str(n).zfill(w)


def _centroid_ll(Q: Polygon) -> Point:
    r = Q[0]
    n = len(r)
    return [sum(p[0] for p in r) / n, sum(p[1] for p in r) / n]


def _angle_around(p: dict, c: Optional[Point]) -> float:
    return (math.atan2(p["lon"] - c[0], p["lat"] - c[1]) + 2.0 * math.pi) % (2.0 * math.pi) if c else 0.0


def plan(
    features: List[dict],
    q: Optional[dict] = None,
    pins: Optional[List[dict]] = None,
    cache: Optional[dict] = None,
    progress: Optional[Callable[[int, int], None]] = None,
    cancel_check: Optional[Callable[[], bool]] = None,
) -> dict:
    """Run full flight plan on WGS 84 features and return segments, control points, D-RTK bases, stats, warnings."""
    import json
    import re

    q = {**DEFAULTS, **(q or {})}
    pins = pins or []
    if cache is None:
        cache = {}
    _, g = options_of(q)
    warnings: List[str] = []
    jobs = []
    for f in features:
        if not f.get("include", True):
            continue
        geom = f.get("geom")
        if geom == "polygon":
            for pi, rings in enumerate(f.get("parts") or []):
                jobs.append({"f": f, "pi": pi, "kind": "area", "rings": rings})
        elif geom == "line":
            for pi, line in enumerate(f.get("parts") or []):
                jobs.append({"f": f, "pi": pi, "kind": "line", "rings": line})

    SEG_KEYS = ("area", "mode", "maxLen", "overlap", "offcut", "angleMode", "angle", "zones", "align", "regular", "regTol")
    CORRIDOR_KEYS = ("maxLen", "overlap", "corridorWidth", "gcpSpacing", "bend", "inset", "shared", "minGcp", "minQc", "qcRatio", "qcDensity")

    parts = []
    for n, j in enumerate(jobs):
        if cancel_check and cancel_check():
            raise CancelledError("cancelled")
        f_ang = j["f"].get("angle")
        qq = {**q, "angleMode": "fixed", "angle": float(f_ang)} if (f_ang is not None and f_ang != "") else q
        keys = CORRIDOR_KEYS if j["kind"] == "line" else SEG_KEYS
        key = f"{j['f'].get('id')}|{j['pi']}|{j['kind']}|{'|'.join(str(qq[k]) for k in keys)}|{len(json.dumps(j['rings']))}"
        r = cache.get(key)
        if r is None:
            try:
                r = segment_part("line" if j["kind"] == "line" else "area", j["rings"], qq, cancel_check=cancel_check)
            except CancelledError:
                raise
            except Exception as exc:
                r = {"problem": str(exc), "segs": [], "zones": []}
            cache[key] = r
        parts.append({**j, "r": r})
        if progress:
            progress(n + 1, len(jobs))

    fp = flight_params(q)
    segments: List[dict] = []
    points: List[dict] = []
    zones: List[dict] = []
    regular: List[dict] = []
    groups: Dict[str, int] = {}
    used_pins = set()

    sup_ll = [{"ll": [float(p["from"][0]), float(p["from"][1])], "kind": p.get("origKind") or p["kind"]}
              for p in pins if p["kind"] != "x" and isinstance(p.get("from"), (list, tuple))]
    del_ll = [{"ll": [float(p["lon"]), float(p["lat"])], "kind": p.get("was") if p.get("was") in ("gcp", "qc") else None}
              for p in pins if p["kind"] == "x"]

    for pt in parts:
        f, pi, r = pt["f"], pt["pi"], pt["r"]
        if r.get("problem"):
            warnings.append(f"{f.get('name') or 'Feature ' + str(f.get('index', 0))}: {r['problem']}")
            continue
        frame = r["frame"]

        def to_ll(Q):
            return [[frame.inv(p[0], p[1]) for p in ring] for ring in Q]
        seg_base = len(segments)
        if r.get("reg"):
            regular.append({"fid": f.get("id"), "part": pi, "poly": to_ll(r["P"]), **r["reg"]})
        sup = [{"p": frame.fwd(s["ll"][0], s["ll"][1]), "kind": s["kind"]} for s in sup_ll]
        del_pts = [{"p": frame.fwd(d["ll"][0], d["ll"][1]), "kind": d["kind"]} for d in del_ll]

        def in_fly_tol(p, s):
            return in_poly(p, s["fly"]) or boundary_dist(p, s["fly"]) < 0.05

        def pins_here(test_fn: Callable[[dict], bool]) -> List[dict]:
            mine = []
            for p in pins:
                if p["kind"] != "x" and p.get("id") not in used_pins:
                    obj = {"kind": p["kind"], "p": frame.fwd(p["lon"], p["lat"]), "id": p.get("id")}
                    if test_fn(obj):
                        mine.append(obj)
                        used_pins.add(p.get("id"))
            return mine

        if r["kind"] == "line":
            sup_r = max(30.0, min(120.0, 0.4 * max(1.0, float(q["corridorWidth"]))))

            def near_fn(a, b):
                return math.hypot(a[0] - b[0], a[1] - b[1]) < sup_r
            removed = [{"gcp": 0, "qc": 0} for _ in r["segs"]]
            pts_c = [{**x, "gone": False} for x in r["corridorPoints"]
                     if not any((not s.get("kind") or s["kind"] == x["kind"]) and near_fn(x["p"], s["p"]) for s in sup)]
            for d in del_pts:
                bi = -1
                bd = sup_r * sup_r
                for j, k in enumerate(pts_c):
                    if not k["gone"] and (not d.get("kind") or k["kind"] == d["kind"]):
                        qd = (k["p"][0] - d["p"][0]) ** 2 + (k["p"][1] - d["p"][1]) ** 2
                        if qd < bd:
                            bd = qd
                            bi = j
                if bi >= 0:
                    pts_c[bi]["gone"] = True
                    for idx in pts_c[bi]["m"]:
                        removed[idx][pts_c[bi]["kind"]] += 1
            kept = [k for k in pts_c if not k["gone"]]
            for p in pins_here(lambda x: any(in_fly_tol(x["p"], s) if (x["kind"] == "gcp" and g["shared"]) else in_poly(x["p"], s["core"]) for s in r["segs"])):
                m = [i for i, s in enumerate(r["segs"]) if (in_fly_tol(p["p"], s) if (p["kind"] == "gcp" and g["shared"]) else in_poly(p["p"], s["core"]))]
                kept.append({"p": p["p"], "m": m[:1] if p["kind"] == "qc" else m, "kind": p["kind"], "pinned": p.get("id") or True})
            ctl = {"points": kept, "short": [0] * len(r["segs"]), "removed": removed}
        else:
            local_pins = pins_here(lambda x: any(in_fly_tol(x["p"], s) if (x["kind"] == "gcp" and g["shared"]) else in_poly(x["p"], s["core"]) for s in r["segs"]))
            ctl = place_control(r["P"], r["segs"], g, local_pins, sup, del_pts)

        base = _safe_name(f.get("name")) or ("AOI-" + str(f.get("index", 0)))
        for zi, z in enumerate(r["zones"]):
            zones.append({
                "fid": f.get("id"), "part": pi, "zone": zi, "poly": to_ll(z["poly"]),
                "az": (90.0 - z["ang"] * R2D) % 180.0,
                "n": sum(1 for s in r["segs"] if s.get("zone") == zi),
            })
        for si, s in enumerate(r["segs"]):
            num = groups.get(base, 0) + 1
            groups[base] = num
            corridor = r["kind"] == "line"
            est = estimate_corridor(s["flyLine"], q, fp, max(1.0, float(q["corridorWidth"]))) if corridor else estimate_flight(s["fly"], q, fp)
            ext = (s["len"], max(1.0, float(q["corridorWidth"]))) if corridor else (lambda mr: (mr["w"], mr["h"]))(min_rect(s["core"]))
            segments.append({
                "id": seg_base + si, "fid": f.get("id"), "part": pi, "zone": s.get("zone", 0),
                "kind": "corridor" if corridor else "area", "base": base, "num": num,
                "core": to_ll(s["core"]), "fly": to_ll(s["fly"]), "area": s["area"], "flyArea": s["flyArea"],
                "dims": [max(ext), min(ext)],
                "cutAz": (90.0 - s["ang"] * R2D) % 180.0 if s.get("ang") is not None else None,
                "line": [frame.inv(p[0], p[1]) for p in s["flyLine"]] if corridor else None,
                "est": est, "gcp": 0, "qc": 0,
                "short": ctl["short"][si] if si < len(ctl["short"]) else 0,
                "removed": ctl["removed"][si] if (ctl.get("removed") and si < len(ctl["removed"])) else {"gcp": 0, "qc": 0},
                "flags": [], "station": "",
            })
        for c in ctl["points"]:
            lon, lat = frame.inv(c["p"][0], c["p"][1])
            points.append({
                "kind": c["kind"], "lon": lon, "lat": lat,
                "segs": [seg_base + i for i in c["m"]],
                "pinned": bool(c.get("pinned")), "pin": c["pinned"] if isinstance(c.get("pinned"), str) else None,
            })

    width_map: Dict[str, int] = {}
    for s in segments:
        width_map[s["base"]] = max(width_map.get(s["base"], 2), len(str(groups[s["base"]])))
    for s in segments:
        s["name"] = s["base"] if (groups[s["base"]] == 1 and re.search(r"-\d+$", s["base"])) else f"{s['base']}-{_pad(s['num'], width_map[s['base']])}"

    def first_seg(p):
        return min(p["segs"]) if p["segs"] else 10**9
    seg_ctr = [_centroid_ll(s["core"]) for s in segments]

    def order_key(p):
        return (first_seg(p), _angle_around(p, seg_ctr[first_seg(p)]) if first_seg(p) < len(seg_ctr) else 0.0)
    gcps = sorted([p for p in points if p["kind"] == "gcp"], key=order_key)
    qcs = sorted([p for p in points if p["kind"] == "qc"], key=order_key)
    wg = max(2, len(str(len(gcps))))
    wq = max(2, len(str(len(qcs))))
    for i, p in enumerate(gcps):
        p["name"] = "GCP-" + _pad(i + 1, wg)
    for i, p in enumerate(qcs):
        p["name"] = "QC-" + _pad(i + 1, wq)
    all_pts = gcps + qcs
    for p in all_pts:
        for idx in p["segs"]:
            if p["kind"] == "gcp":
                segments[idx]["gcp"] += 1
            else:
                segments[idx]["qc"] += 1

    bases: List[dict] = []
    if q.get("bases") and segments:
        lo0 = min(p[0] for s in segments for p in s["fly"][0])
        lo1 = max(p[0] for s in segments for p in s["fly"][0])
        la0 = min(p[1] for s in segments for p in s["fly"][0])
        la1 = max(p[1] for s in segments for p in s["fly"][0])
        fr = local_frame(0.5 * (lo0 + lo1), 0.5 * (la0 + la1))
        seg_pts = [[fr.fwd(p[0], p[1]) for p in s["fly"][0]] for s in segments]
        rng_m = max(0.1, float(q["baseRange"])) * 1000.0
        for b in place_bases(seg_pts, rng_m):
            lon, lat = fr.inv(b["p"][0], b["p"][1])
            bases.append({"kind": "base", "lon": lon, "lat": lat, "radius": b["r"], "range": rng_m, "segs": b["segs"], "over": b["over"]})
        bases.sort(key=lambda b: min(b["segs"]))
        for i, b in enumerate(bases):
            b["name"] = "D-RTK-" + _pad(i + 1, 2)
            for si in b["segs"]:
                segments[si]["station"] = b["name"]
        for b in bases:
            if b["over"]:
                warnings.append(f"{b['name']}: one segment is larger than the base range ({rng_m / 1000.0:.1f} km).")

    T = float(q["area"]) * 1e6
    for s in segments:
        min_g = int(q["minGcp"]) if s["kind"] == "corridor" else gcp_need(s["area"], g)
        rm = s["removed"]
        if s["gcp"] < min_g:
            s["flags"].append(["warn", f"{s['gcp']} of {min_g} GCPs: {rm['gcp']} removed by hand"] if rm["gcp"]
                              else ["err", f"{s['gcp']} of {min_g} GCPs: no room inside the inset"])
        if s["qc"] < int(q["minQc"]):
            s["flags"].append(["warn", f"{s['qc']} of {q['minQc']} QC points: {rm['qc']} removed by hand"] if rm["qc"]
                              else ["err", f"{s['qc']} of {q['minQc']} QC points"])
        if s["dims"][0] > float(q["maxLen"]) * 1.001 + (1.0 if s["kind"] == "corridor" else 0.0):
            s["flags"].append(["warn", f"longer than {q['maxLen']} m ({round(s['dims'][0])} m)"])
        if s["kind"] == "area" and q["mode"] == "min" and s["area"] < T * 0.999:
            s["flags"].append(["info", "smaller than the minimum area"])
        if s["kind"] == "area" and q["mode"] == "max" and s["area"] > T * 1.001:
            s["flags"].append(["warn", "larger than the maximum area"])

    stats = {
        "segments": len(segments),
        "area": sum(s["area"] for s in segments),
        "flyArea": sum(s["flyArea"] for s in segments),
        "gcp": len(gcps),
        "qc": len(qcs),
        "bases": len(bases),
        "minutes": sum(s["est"]["minutes"] for s in segments),
        "flagged": sum(1 for s in segments if any(fl[0] in ("err", "warn") for fl in s["flags"])),
        "sharedGcp": sum(1 for p in gcps if len(p["segs"]) > 1),
        "gsd": fp["gsd"],
        "lineSpacing": fp["lineSp"],
        "speed": fp["speed"],
    }
    unused = [p for p in pins if p["kind"] != "x" and p.get("id") not in used_pins]
    if unused:
        warnings.append(f"{len(unused)} point(s) outside every included area were left out.")
    return {
        "segments": segments, "points": all_pts, "bases": bases, "zones": zones,
        "regular": regular, "stats": stats, "warnings": warnings, "params": q,
        "unusedPins": [p.get("id") for p in unused],
    }
