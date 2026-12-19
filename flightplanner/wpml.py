# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Pure-Python DJI WPML (.kmz) waypoint mission generator for DJI Pilot 2 & FlightHub 2.

Generates valid WPML v1.0.2 archives containing:
  wpmz/template.kml
  wpmz/waylines.wpml

Zero third-party dependencies — safe for both the desktop app and the QGIS plugin.
"""

import io
import math
import time
import zipfile

from .geodesy import Ellipsoid, TransverseMercator

WPML_FOLDER = "WPML Missions for DJI Pilot 2"
_WGS84 = Ellipsoid("WGS 84", 6378137.0, 298.257223563)

CAMERAS = {
    "p1_35": {"label": "Zenmuse P1, 35 mm", "w": 35.9, "h": 24.0, "f": 35.0, "px": 8192, "interval": 0.7},
    "p1_24": {"label": "Zenmuse P1, 24 mm", "w": 35.9, "h": 24.0, "f": 24.0, "px": 8192, "interval": 0.7},
    "p1_50": {"label": "Zenmuse P1, 50 mm", "w": 35.9, "h": 24.0, "f": 50.0, "px": 8192, "interval": 0.7},
    "m3e": {"label": "Mavic 3 Enterprise", "w": 17.3, "h": 13.0, "f": 12.29, "px": 5280, "interval": 0.7},
    "m4e": {"label": "Matrice 4E, wide", "w": 17.3, "h": 13.0, "f": 12.29, "px": 5280, "interval": 0.5},
    "p4r": {"label": "Phantom 4 RTK", "w": 13.2, "h": 8.8, "f": 8.8, "px": 5472, "interval": 2.0},
}

WPML_DRONES = {
    "m350_p1": {"label": "Matrice 350 RTK + Zenmuse P1", "drone": 89, "sub": 0, "payload": 45, "pos": 0},
    "m300_p1": {"label": "Matrice 300 RTK + Zenmuse P1", "drone": 60, "sub": 0, "payload": 45, "pos": 0},
    "m3e": {"label": "Mavic 3 Enterprise (M3E)", "drone": 77, "sub": 0, "payload": 66, "pos": 0},
    "m4e": {"label": "Matrice 4E (Wide)", "drone": 99, "sub": 0, "payload": 88, "pos": 0},
}

FINISH_ACTIONS = ("goHome", "noAction", "autoLand", "gotoFirstWaypoint")
HEIGHT_MODES = ("relativeToStartPoint", "EGM96", "WGS84", "aboveGroundLevel")


def _esc(text):
    return str(text).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def default_wpml_aircraft(camera_key):
    """Map a Flight Planner camera preset key to the matching WPML aircraft/payload profile."""
    ck = str(camera_key or "").lower()
    if ck.startswith("p1_"):
        return "m350_p1"
    if ck == "m4e":
        return "m4e"
    return "m3e"


def camera_of(params):
    p = params or {}
    if p.get("camera") == "custom":
        return {
            "label": "Custom",
            "w": max(0.1, float(p.get("sw") or 35.9)),
            "h": max(0.1, float(p.get("sh") or 24.0)),
            "f": max(0.1, float(p.get("focal") or 35.0)),
            "px": max(1.0, float(p.get("px") or 8192.0)),
            "interval": max(0.01, float(p.get("interval") or 0.7)),
        }
    return CAMERAS.get(p.get("camera"), CAMERAS["p1_35"])


def flight_params(params):
    p = params or {}
    cam = camera_of(p)
    alt = max(1.0, float(p.get("alt") or 100.0))
    w = max(0.1, float(cam["w"]))
    h = max(0.1, float(cam["h"]))
    focal = max(0.1, float(cam["f"]))
    px = max(1.0, float(cam["px"]))
    interval = max(0.01, float(cam["interval"]))
    side = max(0.0, min(99.0, float(p.get("side") if p.get("side") is not None else 70.0)))
    front = max(0.0, min(99.0, float(p.get("front") if p.get("front") is not None else 80.0)))
    across = alt * w / focal
    along = alt * h / focal
    line_sp = max(0.1, across * (1.0 - side / 100.0))
    shot_sp = max(0.1, along * (1.0 - front / 100.0))
    speed = max(1.0, min(max(1.0, float(p.get("speed") or 15.0)), shot_sp / interval))
    return {
        "cam": cam,
        "alt": alt,
        "gsd": alt * w / px / focal * 100.0,
        "across": across,
        "along": along,
        "lineSp": line_sp,
        "shotSp": shot_sp,
        "speed": speed,
    }


def _local_frame(lon0, lat0):
    tm = TransverseMercator(_WGS84, lon0, k0=1.0, false_easting=0.0, false_northing=0.0)
    x0, y0 = tm.forward(lat0, lon0)

    def fwd(lon, lat):
        x, y = tm.forward(lat, lon)
        return [x - x0, y - y0]

    def inv(x, y):
        la, lo = tm.inverse(x + x0, y + y0)
        return [lo, la]

    return fwd, inv


def _part_frame(rings):
    r = rings[0]
    lon_ref = r[0][0]
    xs = [lon_ref + (((p[0] - lon_ref + 180.0) % 360.0) - 180.0) for p in r]
    ys = [p[1] for p in r]
    lon0 = ((0.5 * (min(xs) + max(xs)) + 180.0) % 360.0) - 180.0
    return _local_frame(lon0, 0.5 * (min(ys) + max(ys)))


def _rot_pt(pt, ang):
    c, s = math.cos(ang), math.sin(ang)
    return [pt[0] * c + pt[1] * s, -pt[0] * s + pt[1] * c]


def _unrot_pt(pt, ang):
    c, s = math.cos(ang), math.sin(ang)
    return [pt[0] * c - pt[1] * s, pt[0] * s + pt[1] * c]


def _hull(pts):
    if len(pts) <= 2:
        return pts[:]
    pts_s = sorted(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lo, hi = [], []
    for p in pts_s:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts_s):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def _min_rect_angle(rings):
    h = _hull([p for r in rings for p in r])
    if len(h) < 3:
        return 0.0
    best_a, best_ang = math.inf, 0.0
    n = len(h)
    for i in range(n):
        a, b = h[i], h[(i + 1) % n]
        ang = math.atan2(b[1] - a[1], b[0] - a[0])
        c, s = math.cos(ang), math.sin(ang)
        x0 = y0 = math.inf
        x1 = y1 = -math.inf
        for p in h:
            u = p[0] * c + p[1] * s
            v = -p[0] * s + p[1] * c
            if u < x0:
                x0 = u
            if u > x1:
                x1 = u
            if v < y0:
                y0 = v
            if v > y1:
                y1 = v
        w, ht = x1 - x0, y1 - y0
        area = w * ht
        if area < best_a:
            best_a = area
            best_ang = ang if w >= ht else ang + math.pi / 2.0
    return best_ang


def _offset_line(line_pts, d):
    if len(line_pts) < 2 or abs(d) < 1e-9:
        return [p[:] for p in line_pts]
    norms = []
    for i in range(len(line_pts) - 1):
        dx = line_pts[i + 1][0] - line_pts[i][0]
        dy = line_pts[i + 1][1] - line_pts[i][1]
        ln = math.hypot(dx, dy) or 1.0
        norms.append([-dy / ln, dx / ln])
    out = []
    for i, p in enumerate(line_pts):
        if i == 0:
            n = norms[0]
            out.append([p[0] + n[0] * d, p[1] + n[1] * d])
        elif i == len(line_pts) - 1:
            n = norms[-1]
            out.append([p[0] + n[0] * d, p[1] + n[1] * d])
        else:
            n1, n2 = norms[i - 1], norms[i]
            bx, by = n1[0] + n2[0], n1[1] + n2[1]
            bl = math.hypot(bx, by)
            if bl < 1e-6:
                out.append([p[0] + n1[0] * d, p[1] + n1[1] * d])
            else:
                bx /= bl
                by /= bl
                dot = max(0.35, bx * n1[0] + by * n1[1])
                out.append([p[0] + bx * d / dot, p[1] + by * d / dot])
    return out


def _extend_ends(line_pts, ext_m):
    if len(line_pts) < 2 or ext_m <= 0.0:
        return [p[:] for p in line_pts]
    out = [p[:] for p in line_pts]
    dx0 = out[1][0] - out[0][0]
    dy0 = out[1][1] - out[0][1]
    l0 = math.hypot(dx0, dy0)
    if l0 > 1e-6:
        out[0] = [out[0][0] - ext_m * dx0 / l0, out[0][1] - ext_m * dy0 / l0]
    dx1 = out[-1][0] - out[-2][0]
    dy1 = out[-1][1] - out[-2][1]
    l1 = math.hypot(dx1, dy1)
    if l1 > 1e-6:
        out[-1] = [out[-1][0] + ext_m * dx1 / l1, out[-1][1] + ext_m * dy1 / l1]
    return out


def _segment_passes_ll(segment, params, extend_lead=True):
    """Return ordered boustrophedon passes in WGS84 lon/lat for a polygon or corridor segment."""
    fp = flight_params(params)
    lead = 0.5 * fp["along"] if extend_lead else 0.0

    if segment.get("kind") == "corridor" and segment.get("flyLine"):
        line_ll = segment["flyLine"]
        fwd, inv = _local_frame(line_ll[0][0], line_ll[0][1])
        pts = [fwd(p[0], p[1]) for p in line_ll]
        width = max(1.0, float((params or {}).get("corridorWidth") or 100.0))
        passes_n = max(1, int(math.ceil(width / fp["lineSp"] - 1e-9)))
        out = []
        for j in range(passes_n):
            d = (j + 0.5) * width / passes_n - width / 2.0
            off = _extend_ends(_offset_line(pts, d), lead)
            if j % 2:
                off = list(reversed(off))
            out.append([inv(p[0], p[1]) for p in off])
        return out, fp

    fly_ll = segment["fly"]
    fwd, inv = _part_frame(fly_ll)
    Q = [[fwd(p[0], p[1]) for p in r] for r in fly_ll]
    ang = _min_rect_angle(Q)
    R = [[_rot_pt(p, ang) for p in r] for r in Q]
    vs = [p[1] for r in R for p in r]
    v0, v1 = min(vs), max(vs)
    V = v1 - v0
    nl = max(1, int(math.ceil(V / fp["lineSp"] - 1e-9)))
    out = []
    for j in range(nl):
        v = v0 + V * (j + 0.5) / nl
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
        u0, u1 = min(xs) - lead, max(xs) + lead
        ends = (u1, u0) if (j % 2) else (u0, u1)
        out.append([inv(*_unrot_pt([u, v], ang)) for u in ends])
    return out, fp


def build_segment_waypoints(segment, params):
    """Build ordered waypoints + active mapping pass index ranges for one flight segment."""
    passes_ll, fp = _segment_passes_ll(segment, params, extend_lead=True)
    waypoints = []
    passes = []
    for pass_pts in passes_ll:
        if len(pass_pts) < 2:
            continue
        s_idx = len(waypoints)
        for pt in pass_pts:
            waypoints.append([float(pt[0]), float(pt[1])])
        e_idx = len(waypoints) - 1
        passes.append((s_idx, e_idx))

    total_m = 0.0
    if len(waypoints) >= 2:
        fwd, _ = _local_frame(waypoints[0][0], waypoints[0][1])
        loc = [fwd(p[0], p[1]) for p in waypoints]
        for i in range(1, len(loc)):
            total_m += math.hypot(loc[i][0] - loc[i - 1][0], loc[i][1] - loc[i - 1][1])
    duration_s = total_m / fp["speed"] if fp["speed"] > 0 else 0.0
    return {
        "waypoints": waypoints,
        "passes": passes,
        "distance_m": total_m,
        "duration_s": duration_s,
        "shot_spacing_m": fp["shotSp"],
        "speed_ms": fp["speed"],
        "alt_m": fp["alt"],
    }


def _mission_config_xml(drone_info, speed_ms, finish_action):
    return (
        "    <wpml:missionConfig>\n"
        "      <wpml:flyToWaylineMode>safely</wpml:flyToWaylineMode>\n"
        f"      <wpml:finishAction>{_esc(finish_action)}</wpml:finishAction>\n"
        "      <wpml:exitOnRCLost>executeLostAction</wpml:exitOnRCLost>\n"
        "      <wpml:executeRCLostAction>goBack</wpml:executeRCLostAction>\n"
        "      <wpml:takeOffSecurityHeight>20</wpml:takeOffSecurityHeight>\n"
        f"      <wpml:globalTransitionalSpeed>{speed_ms:.2f}</wpml:globalTransitionalSpeed>\n"
        "      <wpml:droneInfo>\n"
        f"        <wpml:droneEnumValue>{drone_info['drone']}</wpml:droneEnumValue>\n"
        f"        <wpml:droneSubEnumValue>{drone_info['sub']}</wpml:droneSubEnumValue>\n"
        "      </wpml:droneInfo>\n"
        "      <wpml:payloadInfo>\n"
        f"        <wpml:payloadEnumValue>{drone_info['payload']}</wpml:payloadEnumValue>\n"
        f"        <wpml:payloadSubEnumValue>0</wpml:payloadSubEnumValue>\n"
        f"        <wpml:payloadPositionIndex>{drone_info['pos']}</wpml:payloadPositionIndex>\n"
        "      </wpml:payloadInfo>\n"
        "    </wpml:missionConfig>\n"
    )


def _template_kml(name, mission, drone_info, height_mode, finish_action):
    now_ms = int(time.time() * 1000)
    alt = mission["alt_m"]
    spd = mission["speed_ms"]
    pms = []
    for idx, (lon, lat) in enumerate(mission["waypoints"]):
        pms.append(
            "      <Placemark>\n"
            f"        <Point><coordinates>{lon:.9f},{lat:.9f}</coordinates></Point>\n"
            f"        <wpml:index>{idx}</wpml:index>\n"
            f"        <wpml:ellipsoidHeight>{alt:.2f}</wpml:ellipsoidHeight>\n"
            f"        <wpml:height>{alt:.2f}</wpml:height>\n"
            "        <wpml:useGlobalHeight>1</wpml:useGlobalHeight>\n"
            "        <wpml:useGlobalSpeed>1</wpml:useGlobalSpeed>\n"
            "        <wpml:useGlobalHeadingParam>1</wpml:useGlobalHeadingParam>\n"
            "        <wpml:useGlobalTurnParam>1</wpml:useGlobalTurnParam>\n"
            "        <wpml:useStraightLine>1</wpml:useStraightLine>\n"
            "      </Placemark>\n"
        )
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="http://www.dji.com/wpmz/1.0.2">\n'
        "  <Document>\n"
        f"    <name>{_esc(name)}</name>\n"
        "    <wpml:author>Aerial Survey Flight Planner</wpml:author>\n"
        f"    <wpml:createTime>{now_ms}</wpml:createTime>\n"
        f"    <wpml:updateTime>{now_ms}</wpml:updateTime>\n"
        + _mission_config_xml(drone_info, spd, finish_action)
        + "    <Folder>\n"
        "      <wpml:templateType>waypoint</wpml:templateType>\n"
        "      <wpml:templateId>0</wpml:templateId>\n"
        "      <wpml:waylineCoordinateSysParam>\n"
        "        <wpml:coordinateMode>WGS84</wpml:coordinateMode>\n"
        f"        <wpml:heightMode>{_esc(height_mode)}</wpml:heightMode>\n"
        "      </wpml:waylineCoordinateSysParam>\n"
        f"      <wpml:autoFlightSpeed>{spd:.2f}</wpml:autoFlightSpeed>\n"
        f"      <wpml:globalHeight>{alt:.2f}</wpml:globalHeight>\n"
        "      <wpml:caliFlightEnable>0</wpml:caliFlightEnable>\n"
        "      <wpml:gimbalPitchMode>manual</wpml:gimbalPitchMode>\n"
        "      <wpml:globalWaypointHeadingParam>\n"
        "        <wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode>\n"
        "        <wpml:waypointHeadingAngle>0</wpml:waypointHeadingAngle>\n"
        "        <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>\n"
        "        <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>\n"
        "      </wpml:globalWaypointHeadingParam>\n"
        "      <wpml:globalWaypointTurnParam>\n"
        "        <wpml:waypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:waypointTurnMode>\n"
        "        <wpml:waypointTurnDampingDist>0</wpml:waypointTurnDampingDist>\n"
        "      </wpml:globalWaypointTurnParam>\n"
        "      <wpml:globalUseStraightLine>1</wpml:globalUseStraightLine>\n"
        + "".join(pms)
        + "    </Folder>\n"
        "  </Document>\n"
        "</kml>\n"
    )


def _waylines_wpml(mission, drone_info, height_mode, finish_action, gimbal_pitch):
    alt = mission["alt_m"]
    spd = mission["speed_ms"]
    shot_sp = mission["shot_spacing_m"]
    pos_idx = drone_info["pos"]

    pms = []
    for idx, (lon, lat) in enumerate(mission["waypoints"]):
        pms.append(
            "      <Placemark>\n"
            f"        <Point><coordinates>{lon:.9f},{lat:.9f}</coordinates></Point>\n"
            f"        <wpml:index>{idx}</wpml:index>\n"
            f"        <wpml:executeHeight>{alt:.2f}</wpml:executeHeight>\n"
            f"        <wpml:waypointSpeed>{spd:.2f}</wpml:waypointSpeed>\n"
            "        <wpml:waypointHeadingParam>\n"
            "          <wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode>\n"
            "          <wpml:waypointHeadingAngle>0</wpml:waypointHeadingAngle>\n"
            "          <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>\n"
            "          <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>\n"
            "        </wpml:waypointHeadingParam>\n"
            "        <wpml:waypointTurnParam>\n"
            "          <wpml:waypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:waypointTurnMode>\n"
            "          <wpml:waypointTurnDampingDist>0</wpml:waypointTurnDampingDist>\n"
            "        </wpml:waypointTurnParam>\n"
            "        <wpml:useStraightLine>1</wpml:useStraightLine>\n"
            "      </Placemark>\n"
        )

    groups = [
        "      <wpml:actionGroup>\n"
        "        <wpml:actionGroupId>0</wpml:actionGroupId>\n"
        "        <wpml:actionGroupStartIndex>0</wpml:actionGroupStartIndex>\n"
        "        <wpml:actionGroupEndIndex>0</wpml:actionGroupEndIndex>\n"
        "        <wpml:actionGroupMode>sequence</wpml:actionGroupMode>\n"
        "        <wpml:actionTrigger>\n"
        "          <wpml:actionTriggerType>reachPoint</wpml:actionTriggerType>\n"
        "        </wpml:actionTrigger>\n"
        "        <wpml:action>\n"
        "          <wpml:actionId>0</wpml:actionId>\n"
        "          <wpml:actionActuatorFunc>gimbalRotate</wpml:actionActuatorFunc>\n"
        "          <wpml:actionActuatorFuncParam>\n"
        "            <wpml:gimbalHeadingYawBase>aircraft</wpml:gimbalHeadingYawBase>\n"
        "            <wpml:gimbalRotateMode>absoluteAngle</wpml:gimbalRotateMode>\n"
        "            <wpml:gimbalPitchRotateEnable>1</wpml:gimbalPitchRotateEnable>\n"
        f"            <wpml:gimbalPitchRotateAngle>{gimbal_pitch:.1f}</wpml:gimbalPitchRotateAngle>\n"
        "            <wpml:gimbalRollRotateEnable>0</wpml:gimbalRollRotateEnable>\n"
        "            <wpml:gimbalRollRotateAngle>0</wpml:gimbalRollRotateAngle>\n"
        "            <wpml:gimbalYawRotateEnable>0</wpml:gimbalYawRotateEnable>\n"
        "            <wpml:gimbalYawRotateAngle>0</wpml:gimbalYawRotateAngle>\n"
        "            <wpml:gimbalRotateTimeEnable>0</wpml:gimbalRotateTimeEnable>\n"
        "            <wpml:gimbalRotateTime>0</wpml:gimbalRotateTime>\n"
        f"            <wpml:payloadPositionIndex>{pos_idx}</wpml:payloadPositionIndex>\n"
        "          </wpml:actionActuatorFuncParam>\n"
        "        </wpml:action>\n"
        "      </wpml:actionGroup>\n"
    ]

    for gid, (s_idx, e_idx) in enumerate(mission["passes"], start=1):
        groups.append(
            "      <wpml:actionGroup>\n"
            f"        <wpml:actionGroupId>{gid}</wpml:actionGroupId>\n"
            f"        <wpml:actionGroupStartIndex>{s_idx}</wpml:actionGroupStartIndex>\n"
            f"        <wpml:actionGroupEndIndex>{e_idx}</wpml:actionGroupEndIndex>\n"
            "        <wpml:actionGroupMode>sequence</wpml:actionGroupMode>\n"
            "        <wpml:actionTrigger>\n"
            "          <wpml:actionTriggerType>multipleDistance</wpml:actionTriggerType>\n"
            f"          <wpml:actionTriggerParam>{shot_sp:.2f}</wpml:actionTriggerParam>\n"
            "        </wpml:actionTrigger>\n"
            "        <wpml:action>\n"
            "          <wpml:actionId>0</wpml:actionId>\n"
            "          <wpml:actionActuatorFunc>takePhoto</wpml:actionActuatorFunc>\n"
            "          <wpml:actionActuatorFuncParam>\n"
            f"            <wpml:payloadPositionIndex>{pos_idx}</wpml:payloadPositionIndex>\n"
            "            <wpml:useGlobalPayloadLensIndex>1</wpml:useGlobalPayloadLensIndex>\n"
            "          </wpml:actionActuatorFuncParam>\n"
            "        </wpml:action>\n"
            "      </wpml:actionGroup>\n"
        )

    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="http://www.dji.com/wpmz/1.0.2">\n'
        "  <Document>\n"
        + _mission_config_xml(drone_info, spd, finish_action)
        + "    <Folder>\n"
        "      <wpml:templateId>0</wpml:templateId>\n"
        "      <wpml:waylineId>0</wpml:waylineId>\n"
        f"      <wpml:executeHeightMode>{_esc(height_mode)}</wpml:executeHeightMode>\n"
        f"      <wpml:autoFlightSpeed>{spd:.2f}</wpml:autoFlightSpeed>\n"
        f"      <wpml:distance>{mission['distance_m']:.1f}</wpml:distance>\n"
        f"      <wpml:duration>{mission['duration_s']:.1f}</wpml:duration>\n"
        + "".join(pms)
        + "".join(groups)
        + "    </Folder>\n"
        "  </Document>\n"
        "</kml>\n"
    )


def segment_wpml_kmz(name, segment, params, wpml_opts=None):
    """Build a DJI Pilot 2 / FlightHub 2 WPML .kmz archive as bytes for one segment."""
    opts = wpml_opts or {}
    aircraft_key = opts.get("aircraft") or default_wpml_aircraft((params or {}).get("camera"))
    drone_info = WPML_DRONES.get(aircraft_key, WPML_DRONES["m3e"])
    gimbal_pitch = max(-90.0, min(0.0, float(opts.get("gimbalPitch") if opts.get("gimbalPitch") is not None else -90.0)))
    finish_action = opts.get("finishAction") if opts.get("finishAction") in FINISH_ACTIONS else "goHome"
    height_mode = opts.get("heightMode") if opts.get("heightMode") in HEIGHT_MODES else "relativeToStartPoint"

    mission = build_segment_waypoints(segment, params)
    if len(mission["waypoints"]) < 2:
        raise ValueError(f"{name}: could not generate WPML waypoints for segment")

    tpl_xml = _template_kml(name, mission, drone_info, height_mode, finish_action)
    wpl_xml = _waylines_wpml(mission, drone_info, height_mode, finish_action, gimbal_pitch)

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("wpmz/template.kml", tpl_xml.encode("utf-8"))
        zf.writestr("wpmz/waylines.wpml", wpl_xml.encode("utf-8"))
    return buf.getvalue()
