"""Reading an area of interest (SoW / AOI) from the files a client sends.

KML, KMZ, Shapefile (.shp with its .dbf/.prj, or zipped), GeoJSON, GeoPackage, GPX and CSV
(boundary or centre-line points, grouped by a column when there is one). Every reader returns
the same layout, in WGS 84 longitude/latitude:

    {"name", "path", "format", "crs", "features": [feature...], "notes": [[level, text]...]}
    feature = {"index", "name", "attrs", "geom": "polygon" | "line" | "point", "parts", "problem"}

parts: polygon -> [polygon...], polygon = [outer ring, hole...], ring = [[lon, lat]...] (open,
the closing vertex is dropped); line -> [[[lon, lat]...]...]; point -> [[lon, lat]...].
Plain Python standard library.
"""
import csv
import io
import math
import os
import re
import sqlite3
import struct
import tempfile
import zipfile
import xml.etree.ElementTree as ET
from html import unescape
from pathlib import Path
from urllib.parse import quote as _url_quote

from . import crs as crsmod

EXTENSIONS = (".kml", ".kmz", ".shp", ".zip", ".geojson", ".json", ".gpkg", ".gpx", ".csv", ".txt")
NAME_KEYS = ("name", "label", "title", "block", "block_id", "block_name", "site", "location", "loc_name",
             "aoi", "aoi_name", "area_name", "id")


class ReadError(Exception):
    """A file that cannot be read; the message is meant for the user."""


# ---- small helpers ---------------------------------------------------------------------------------
def _local(tag):
    return tag.rsplit("}", 1)[-1].rsplit(":", 1)[-1] if isinstance(tag, str) else ""


def _child(el, name):
    return next((c for c in el if _local(c.tag) == name), None)


def _text(el, name):
    c = _child(el, name)
    return (c.text or "").strip() if c is not None else ""


def _open_ring(ring):
    """Drop the closing vertex and repeated vertices."""
    out = []
    for p in ring:
        if not out or p[0] != out[-1][0] or p[1] != out[-1][1]:
            out.append(p)
    if len(out) > 1 and out[0][0] == out[-1][0] and out[0][1] == out[-1][1]:
        out.pop()
    return out


def _signed_area(ring):
    s = 0.0
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return s / 2


def _inside(pt, ring):
    x, y = pt
    c = False
    n = len(ring)
    j = n - 1
    for i in range(n):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def _ring_probe(ring):
    """A point strictly inside a simple ring (midpoint of the longest horizontal chord at several levels),
    falling back to its first vertex. Avoids boundary-touching ambiguities in group_rings."""
    ys = [p[1] for p in ring]
    y0, y1 = min(ys), max(ys)
    if y1 <= y0:
        return ring[0]
    best, best_len = None, -1.0
    n = len(ring)
    for f in (0.5, 0.3, 0.7, 0.15, 0.85):
        y = y0 + (y1 - y0) * f + 1e-12
        xs = []
        j = n - 1
        for i in range(n):
            xi, yi = ring[i]
            xj, yj = ring[j]
            if (yi > y) != (yj > y):
                xs.append(xi + (y - yi) * (xj - xi) / (yj - yi))
            j = i
        xs.sort()
        for k in range(0, len(xs) - 1, 2):
            span = xs[k + 1] - xs[k]
            if span > best_len:
                best_len = span
                best = [(xs[k] + xs[k + 1]) / 2.0, y]
    return best if best is not None else ring[0]


def group_rings(rings):
    """Rings of unknown role -> polygons [outer, holes...]: a ring inside another ring
    (by an interior probe point, nesting depth odd) is a hole of the smallest ring around it."""
    rings = [r for r in (_open_ring(r) for r in rings) if len(r) >= 3]
    order = sorted(range(len(rings)), key=lambda i: -abs(_signed_area(rings[i])))
    polys, outers = [], []          # outers: (ring index, polygon)
    for i in order:
        r = rings[i]
        probe = _ring_probe(r)
        holder = None
        for j, poly in reversed(outers):
            if _inside(probe, rings[j]):
                holder = (j, poly)
                break
        if holder is None:
            poly = [r]
            polys.append(poly)
            outers.append((i, poly))
        else:
            # inside an outer: a hole unless it is inside one of that outer's holes (an island)
            in_hole = any(_inside(probe, h) for h in holder[1][1:])
            if in_hole:
                poly = [r]
                polys.append(poly)
                outers.append((i, poly))
            else:
                holder[1].append(r)
    return polys


def _pick_name(attrs):
    low = {k.lower(): (k, v) for k, v in attrs.items()}
    for key in NAME_KEYS:
        if key in low:
            v = str(low[key][1] or "").strip()
            if v and v.lower() not in ("none", "null", "<null>", "nan"):
                return v
    return ""


def _feature(index, name, attrs, geom, parts, problem=""):
    return {"index": index, "name": name, "attrs": attrs, "geom": geom, "parts": parts, "problem": problem}


def _check_lonlat(x, y):
    if not (math.isfinite(x) and math.isfinite(y)) or not (-180.0 <= x <= 180.0 and -90.0 <= y <= 90.0):
        raise ValueError("%s, %s is not a longitude, latitude" % (x, y))


# ---- KML / KMZ ------------------------------------------------------------------------------------
def _load_xml(data):
    if data.startswith(b"\xef\xbb\xbf"):
        data = data[3:]
    try:
        return ET.fromstring(data)
    except ET.ParseError as exc:
        if "unbound prefix" not in str(exc):
            raise ReadError("not a readable KML file (%s)" % exc)
    text = data.decode("utf-8", "replace")
    declare = {"gx": "http://www.google.com/kml/ext/2.2", "kml": "http://www.opengis.net/kml/2.2",
               "atom": "http://www.w3.org/2005/Atom", "xsi": "http://www.w3.org/2001/XMLSchema-instance",
               "xal": "urn:oasis:names:tc:ciq:xsdschema:xAL:2.0"}
    match = re.search(r"<(\w+:)?kml\b[^>]*", text)
    if not match:
        raise ReadError("not a KML file: no <kml> element")
    add = "".join(' xmlns:%s="%s"' % (p, uri) for p, uri in declare.items() if "xmlns:%s=" % p not in match.group(0))
    text = text[:match.end()] + add + text[match.end():]
    try:
        return ET.fromstring(text.encode("utf-8"))
    except ET.ParseError as exc:
        raise ReadError("not a readable KML file (%s)" % exc)


def _kml_coords(text):
    text = re.sub(r"\s*,\s*", ",", (text or "").strip())
    out = []
    for item in text.split():
        parts = item.split(",")
        if len(parts) < 2:
            raise ValueError("'%s' is not lon,lat[,alt]" % item[:40])
        x, y = float(parts[0]), float(parts[1])
        _check_lonlat(x, y)
        out.append([x, y])
    return out


_TD_PAIR = re.compile(r"<td[^>]*>(.*?)</td>\s*<td[^>]*>(.*?)</td>", re.S | re.I)


def _description_table(desc):
    """Attribute pairs from the HTML table that ArcGIS / Global Mapper put in <description>."""
    out = {}
    if not desc or "<td" not in desc.lower():
        return out
    for k, v in _TD_PAIR.findall(desc):
        k = unescape(re.sub(r"<[^>]+>", "", k)).strip()
        v = unescape(re.sub(r"<[^>]+>", "", v)).strip()
        if k and len(k) < 64 and k not in out:
            out[k] = v
    return out


def _kml_attrs(pm):
    out = {}
    ext = _child(pm, "ExtendedData")
    if ext is not None:
        for el in ext.iter():
            tag, key = _local(el.tag), el.get("name")
            if not key:
                continue
            if tag == "SimpleData":
                out[key] = (el.text or "").strip()
            elif tag == "Data":
                out[key] = _text(el, "value")
    for k, v in _description_table(_text(pm, "description")).items():
        out.setdefault(k, v)
    return out


def _kml_geoms(el):
    for child in el:
        tag = _local(child.tag)
        if tag in ("MultiGeometry", "MultiTrack"):
            yield from _kml_geoms(child)
        elif tag in ("Polygon", "LinearRing", "LineString", "Point", "Track"):
            yield tag, child


_GENERIC_KML_NAMES = {"untitled polygon", "untitled path", "untitled placemark", "untitled", "polygon", "path", "placemark"}


def _clean_kml_container(text):
    t = (text or "").strip()
    if t.lower().endswith((".kml", ".kmz")):
        t = t[:-4].strip()
    return "" if t.lower() in _GENERIC_KML_NAMES else t


def read_kml_bytes(data, name):
    root = _load_xml(data)
    if _local(root.tag) not in ("kml", "Document", "Folder", "Placemark"):
        raise ReadError("%s is XML but not KML" % name)
    features, notes = [], []
    file_fallback = _clean_kml_container(Path(name).stem)

    def walk(el, folder):
        for child in el:
            tag = _local(child.tag)
            if tag in ("Document", "Folder"):
                walk(child, _text(child, "name") or folder)
            elif tag == "Placemark":
                attrs = _kml_attrs(child)
                raw_name = _text(child, "name")
                if raw_name and raw_name.strip().lower() not in _GENERIC_KML_NAMES:
                    fname = raw_name
                else:
                    fname = _pick_name(attrs) or _clean_kml_container(folder) or file_fallback or raw_name
                polys, lines, points, problem = [], [], [], ""
                try:
                    for kind, g in _kml_geoms(child):
                        if kind == "Polygon":
                            outer = _child(g, "outerBoundaryIs")
                            ring = _child(outer, "LinearRing") if outer is not None else None
                            if ring is None:
                                raise ValueError("polygon without an outer boundary")
                            rings = [_open_ring(_kml_coords(_text(ring, "coordinates")))]
                            for b in g:
                                if _local(b.tag) == "innerBoundaryIs":
                                    for r in b:
                                        if _local(r.tag) == "LinearRing":
                                            rings.append(_open_ring(_kml_coords(_text(r, "coordinates"))))
                            if len(rings[0]) < 3:
                                raise ValueError("a polygon with fewer than 3 vertices")
                            polys.append([r for r in rings if len(r) >= 3])
                        elif kind == "LinearRing":
                            r = _open_ring(_kml_coords(_text(g, "coordinates")))
                            if len(r) >= 3:
                                polys.append([r])
                        elif kind == "LineString":
                            c = _kml_coords(_text(g, "coordinates"))
                            if len(c) >= 2:
                                lines.append(c)
                        elif kind == "Track":
                            c = []
                            for e in g:
                                if _local(e.tag) == "coord" and e.text:
                                    v = e.text.split()
                                    if len(v) < 2:
                                        raise ValueError("'%s' is not lon lat [alt]" % e.text.strip()[:40])
                                    x, y = float(v[0]), float(v[1])
                                    _check_lonlat(x, y)
                                    c.append([x, y])
                            if len(c) >= 2:
                                lines.append(c)
                        elif kind == "Point":
                            points += _kml_coords(_text(g, "coordinates"))[:1]
                except (ValueError, IndexError) as exc:
                    problem = str(exc)
                idx = len(features) + 1
                if problem:
                    features.append(_feature(idx, fname, attrs, "polygon", [], problem))
                    continue
                if polys:
                    features.append(_feature(idx, fname, attrs, "polygon", polys))
                if lines:
                    features.append(_feature(len(features) + 1, fname, attrs, "line", lines))
                if points:
                    features.append(_feature(len(features) + 1, fname, attrs, "point", points))
    walk(root if _local(root.tag) == "kml" else [root], "")
    if any(_local(e.tag) == "NetworkLink" for e in root.iter()):
        notes.append(["warning", "This file links to other KML files (NetworkLink); those are not read."])
    return features, notes


def read_kmz_bytes(data, name):
    try:
        z = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise ReadError("%s is not a valid KMZ (zip) file" % name)
    names = [n for n in z.namelist() if n.lower().endswith(".kml")]
    if not names:
        raise ReadError("%s is a KMZ without a KML file inside" % name)
    main = next((n for n in names if n.lower() == "doc.kml"), None) or min(names, key=lambda n: (n.count("/"), n))
    return read_kml_bytes(z.read(main), name)


# ---- WKB (GeoPackage) ------------------------------------------------------------------------------
def _wkb(buf, off=0):
    """-> (geom_type, coords, offset) with geom_type in Point/LineString/Polygon/Multi*/Collection."""
    bo = "<" if buf[off] == 1 else ">"
    t = struct.unpack_from(bo + "I", buf, off + 1)[0]
    off += 5
    has_z = bool(t & 0x80000000)
    has_m = bool(t & 0x40000000)
    if t & 0x20000000:
        off += 4                                    # EWKB SRID
    t &= 0x0FFFFFFF
    if t >= 3000:
        has_z = has_m = True
        t -= 3000
    elif t >= 2000:
        has_m = True
        t -= 2000
    elif t >= 1000:
        has_z = True
        t -= 1000
    dim = 2 + has_z + has_m

    def pts(n, o):
        out = []
        for _ in range(n):
            x, y = struct.unpack_from(bo + "dd", buf, o)
            out.append([x, y])
            o += 8 * dim
        return out, o
    if t == 1:
        x, y = struct.unpack_from(bo + "dd", buf, off)
        return "Point", [x, y], off + 8 * dim
    if t == 2:
        n = struct.unpack_from(bo + "I", buf, off)[0]
        c, off = pts(n, off + 4)
        return "LineString", c, off
    if t == 3:
        nr = struct.unpack_from(bo + "I", buf, off)[0]
        off += 4
        rings = []
        for _ in range(nr):
            n = struct.unpack_from(bo + "I", buf, off)[0]
            c, off = pts(n, off + 4)
            rings.append(c)
        return "Polygon", rings, off
    if t in (4, 5, 6, 7):
        n = struct.unpack_from(bo + "I", buf, off)[0]
        off += 4
        items = []
        for _ in range(n):
            g = _wkb(buf, off)
            items.append(g[:2])
            off = g[2]
        return {4: "MultiPoint", 5: "MultiLineString", 6: "MultiPolygon", 7: "GeometryCollection"}[t], items, off
    raise ValueError("unsupported geometry type %d" % t)


def _flatten(gtype, coords, polys, lines, points):
    if gtype == "Point":
        points.append(coords)
    elif gtype == "LineString":
        if len(coords) >= 2:
            lines.append(coords)
    elif gtype == "Polygon":
        rings = [_open_ring(r) for r in coords]
        if rings and len(rings[0]) >= 3:
            polys.append([r for r in rings if len(r) >= 3])
    else:
        for g in coords:
            _flatten(g[0], g[1], polys, lines, points)


def _features_from(items, transform):
    """items: (name, attrs, polys, lines, points) in source coordinates -> features in lon/lat."""
    features = []

    def tr(p):
        x, y = transform(p[0], p[1])
        _check_lonlat(x, y)
        return [x, y]
    for name, attrs, polys, lines, points in items:
        try:
            polys = [[[tr(p) for p in r] for r in poly] for poly in polys]
            lines = [[tr(p) for p in line] for line in lines]
            points = [tr(p) for p in points]
        except (ValueError, OverflowError) as exc:
            features.append(_feature(len(features) + 1, name, attrs, "polygon", [], str(exc)))
            continue
        if polys:
            features.append(_feature(len(features) + 1, name, attrs, "polygon", polys))
        if lines:
            features.append(_feature(len(features) + 1, name, attrs, "line", lines))
        if points:
            features.append(_feature(len(features) + 1, name, attrs, "point", points))
    return features


def _transform_for(c):
    if c is None or (c.kind == "geographic" and c.datum == "wgs84"):
        return lambda x, y: (x, y)
    return c.to_wgs84


def read_gpkg_bytes(data, name):
    fd, tmp = tempfile.mkstemp(suffix=".gpkg")
    try:
        with os.fdopen(fd, "wb") as fh:
            fh.write(data)
        return read_gpkg_path(tmp, name)
    finally:
        try:
            os.remove(tmp)
        except OSError:
            pass


def read_gpkg_path(path, name):
    try:
        uri = "file:%s?mode=ro" % _url_quote(Path(path).as_posix(), safe="/:")
        con = sqlite3.connect(uri, uri=True)
    except sqlite3.Error as exc:
        raise ReadError("cannot open %s: %s" % (name, exc))
    try:
        try:
            layers = con.execute("SELECT table_name, column_name, srs_id FROM gpkg_geometry_columns").fetchall()
        except sqlite3.Error:
            raise ReadError("%s is not a GeoPackage (no gpkg_geometry_columns table)" % name)
        sources = []
        for table, column, srs_id in layers:
            row = con.execute("SELECT organization, organization_coordsys_id, definition FROM gpkg_spatial_ref_sys "
                              "WHERE srs_id=?", (srs_id,)).fetchone()
            c = None
            if row:
                org, code, definition = row
                if (org or "").upper() == "EPSG" and code is not None:
                    c = crsmod.by_epsg(code)
                    if c is None:
                        if definition and definition.strip().lower() not in ("undefined", ""):
                            c = crsmod.from_text(definition)
                        else:
                            raise crsmod.CrsError("coordinate system EPSG:%s in %s is not supported" % (code, table))
                elif definition and definition.strip().lower() not in ("undefined", ""):
                    c = crsmod.from_text(definition)
            cols = [r[1] for r in con.execute('PRAGMA table_info("%s")' % table.replace('"', '""'))]
            col_idx = cols.index(column)
            items = []
            bad_feats = []
            for rec in con.execute('SELECT * FROM "%s"' % table.replace('"', '""')):
                attrs = {k: ("" if v is None else str(v)) for k, v in zip(cols, rec) if k != column and not isinstance(v, bytes)}
                blob = rec[col_idx]
                polys, lines, points = [], [], []
                if blob:
                    blob = bytes(blob)
                    try:
                        if blob[:2] == b"GP":
                            if len(blob) < 8:
                                raise ValueError("truncated GeoPackage geometry header")
                            flags = blob[3]
                            env = (flags >> 1) & 7
                            off = 8 + {0: 0, 1: 32, 2: 48, 3: 48, 4: 64}.get(env, 0)
                            if not flags & 0x10:
                                g = _wkb(blob, off)
                                _flatten(g[0], g[1], polys, lines, points)
                        else:
                            g = _wkb(blob, 0)
                            _flatten(g[0], g[1], polys, lines, points)
                    except (ValueError, IndexError, struct.error) as exc:
                        bad_feats.append((_pick_name(attrs), attrs, str(exc)))
                        continue
                items.append((_pick_name(attrs), attrs, polys, lines, points))
            feats = _features_from(items, _transform_for(c))
            for bname, battrs, bprob in bad_feats:
                feats.append(_feature(len(feats) + 1, bname, battrs, "polygon", [], bprob))
            sources.append((table, c, feats))
        return sources
    finally:
        con.close()


# ---- Shapefile -------------------------------------------------------------------------------------
def _dbf(data, encoding=None):
    if not data or len(data) < 32:
        return []
    n_rec, hlen, rlen = struct.unpack_from("<IHH", data, 4)
    fields, off = [], 32
    while off + 32 <= hlen and data[off] != 0x0D:
        fname = data[off:off + 11].split(b"\x00")[0].decode("latin-1").strip()
        ftype = chr(data[off + 11])
        flen = data[off + 16]
        fields.append((fname, ftype, flen))
        off += 32
    enc = encoding or "utf-8"
    rows, pos = [], hlen
    for _ in range(n_rec):
        rec = data[pos:pos + rlen]
        pos += rlen
        if len(rec) < rlen:
            break
        row, o = {}, 1
        for fname, ftype, flen in fields:
            raw = rec[o:o + flen]
            o += flen
            try:
                v = raw.decode(enc).strip()
            except UnicodeDecodeError:
                v = raw.decode("cp1252", "replace").strip()
            row[fname] = v
        rows.append(row)
    return rows


def _cpg_encoding(text):
    t = (text or "").strip().lower()
    if not t:
        return None
    if t in ("utf-8", "utf8", "65001"):
        return "utf-8"
    if t.isdigit():
        return "cp" + t
    return t


def read_shp_bytes(shp, dbf=b"", prj="", cpg="", name="layer.shp"):
    if len(shp) < 100 or struct.unpack_from(">I", shp, 0)[0] != 9994:
        raise ReadError("%s is not a shapefile" % name)
    c = crsmod.from_text(prj) if prj else None
    rows = _dbf(dbf, _cpg_encoding(cpg))
    items, off, i = [], 100, 0
    try:
        while off + 8 <= len(shp):
            clen = struct.unpack_from(">I", shp, off + 4)[0] * 2
            rec = shp[off + 8:off + 8 + clen]
            off += 8 + clen
            attrs = rows[i] if i < len(rows) else {}
            i += 1
            if len(rec) < 4:
                continue
            st = struct.unpack_from("<i", rec, 0)[0]
            polys, lines, points = [], [], []
            if st in (1, 11, 21):
                x, y = struct.unpack_from("<dd", rec, 4)
                points.append([x, y])
            elif st in (8, 18, 28):
                n = struct.unpack_from("<i", rec, 36)[0]
                for k in range(n):
                    points.append(list(struct.unpack_from("<dd", rec, 40 + 16 * k)))
            elif st in (3, 13, 23, 5, 15, 25):
                nparts, npts = struct.unpack_from("<ii", rec, 36)
                starts = list(struct.unpack_from("<%di" % nparts, rec, 44))
                base = 44 + 4 * nparts
                pts = [list(struct.unpack_from("<dd", rec, base + 16 * k)) for k in range(npts)]
                parts = [pts[s:e] for s, e in zip(starts, starts[1:] + [npts])]
                if st in (3, 13, 23):
                    lines = [p for p in parts if len(p) >= 2]
                else:
                    polys = group_rings(parts)
            elif st != 0:
                raise ReadError("%s: shape type %d (multipatch) is not supported" % (name, st))
            items.append((_pick_name(attrs), attrs, polys, lines, points))
    except struct.error as exc:
        raise ReadError("%s is truncated or corrupted (%s)" % (name, exc))
    return c, _features_from(items, _transform_for(c))


def _is_zip_junk(path):
    parts = path.replace("\\", "/").split("/")
    return any(p == "__MACOSX" or p.startswith("._") for p in parts if p)


def _shp_from_zip(data, name, projected_crs="EPSG:3440"):
    try:
        z = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise ReadError("%s is not a valid zip file" % name)
    names = [n for n in z.namelist() if not n.endswith("/") and not _is_zip_junk(n)]
    shps = [n for n in names if n.lower().endswith(".shp")]
    kmls = [n for n in names if n.lower().endswith((".kml", ".geojson", ".json", ".gpkg", ".csv", ".gpx"))]
    if not shps and not kmls:
        raise ReadError("%s holds no shapefile, KML, GeoJSON, GeoPackage, GPX or CSV" % name)
    out = []
    for s in shps:
        stem = s[:-4]

        def side(ext):
            for n in names:
                if n.lower() == (stem + ext).lower():
                    return z.read(n)
            return b""
        prj_bytes = side(".prj")
        dbf_bytes = side(".dbf")
        notes = []
        if not prj_bytes:
            notes.append(["warning", "No .prj file next to the shapefile: coordinates are taken as WGS 84 lon/lat."])
        c, feats = read_shp_bytes(z.read(s), dbf_bytes, prj_bytes.decode("latin-1"), side(".cpg").decode("latin-1"), Path(s).name)
        if not dbf_bytes:
            notes.append(["info", "No .dbf file next to the shapefile: features have no names."])
        out.append((Path(s).name, "Shapefile", c or crsmod.WGS84_GEO, feats, notes))
    for k in kmls:
        out += read_bytes(z.read(k), Path(k).name, projected_crs=projected_crs)
    return out


# ---- GeoJSON / GPX / CSV ---------------------------------------------------------------------------
def read_geojson_bytes(data, name):
    import json
    try:
        obj = json.loads(data.decode("utf-8-sig"))
    except (ValueError, UnicodeDecodeError) as exc:
        raise ReadError("%s is not valid JSON (%s)" % (name, exc))
    if not isinstance(obj, dict):
        raise ReadError("%s is JSON but not a GeoJSON object" % name)
    c = None
    cr = obj.get("crs")
    if isinstance(cr, dict):
        c = crsmod.from_text(str((cr.get("properties") or {}).get("name", "")))
    feats = obj.get("features") if obj.get("type") == "FeatureCollection" else [obj] if obj.get("type") == "Feature" else [
        {"type": "Feature", "properties": {}, "geometry": obj}]
    items = []
    for f in feats or []:
        if not isinstance(f, dict):
            continue
        g = f.get("geometry") or {}
        attrs = {k: ("" if v is None else str(v)) for k, v in (f.get("properties") or {}).items() if not isinstance(v, (dict, list))}
        polys, lines, points = [], [], []

        def pair(p):
            return [float(p[0]), float(p[1])]

        def walk(geom):
            if not isinstance(geom, dict):
                return
            t = geom.get("type")
            co = geom.get("coordinates")
            if t == "Point" and isinstance(co, (list, tuple)) and len(co) >= 2:
                points.append(pair(co))
            elif t == "MultiPoint" and isinstance(co, list):
                points.extend(pair(p) for p in co if isinstance(p, (list, tuple)) and len(p) >= 2)
            elif t == "LineString" and isinstance(co, list):
                ln = [pair(p) for p in co if isinstance(p, (list, tuple)) and len(p) >= 2]
                if len(ln) >= 2:
                    lines.append(ln)
            elif t == "MultiLineString" and isinstance(co, list):
                for l in co:
                    if isinstance(l, list):
                        ln = [pair(p) for p in l if isinstance(p, (list, tuple)) and len(p) >= 2]
                        if len(ln) >= 2:
                            lines.append(ln)
            elif t == "Polygon" and isinstance(co, list):
                _flatten("Polygon", [[pair(p) for p in r if isinstance(p, (list, tuple)) and len(p) >= 2] for r in co if isinstance(r, list)], polys, lines, points)
            elif t == "MultiPolygon" and isinstance(co, list):
                for poly in co:
                    if isinstance(poly, list):
                        _flatten("Polygon", [[pair(p) for p in r if isinstance(p, (list, tuple)) and len(p) >= 2] for r in poly if isinstance(r, list)], polys, lines, points)
            elif t == "GeometryCollection":
                for gg in geom.get("geometries") or []:
                    walk(gg)
        if g:
            try:
                walk(g)
            except (ValueError, TypeError, IndexError) as exc:
                items.append((_pick_name(attrs), attrs, [], [], []))
                continue
        items.append((_pick_name(attrs), attrs, polys, lines, points))
    return c, _features_from(items, _transform_for(c))


def read_gpx_bytes(data, name):
    raw = data[3:] if data.startswith(b"\xef\xbb\xbf") else data
    root = _load_xml(raw) if raw.lstrip()[:5] == b"<?xml" or b"<gpx" in raw[:400] else None
    if root is None or _local(root.tag) != "gpx":
        raise ReadError("%s is not a GPX file" % name)
    items = []

    def pt_of(el):
        lon, lat = el.get("lon"), el.get("lat")
        if lon is None or lat is None:
            raise ValueError("GPX point missing lon/lat")
        return [float(lon), float(lat)]

    for el in root:
        tag = _local(el.tag)
        if tag == "trk":
            segs = []
            for child in el:
                if _local(child.tag) == "trkseg":
                    line = [pt_of(p) for p in child if _local(p.tag) == "trkpt"]
                    if len(line) >= 2:
                        segs.append(line)
            if segs:
                items.append((_text(el, "name"), {}, [], segs, []))
        elif tag == "rte":
            line = [pt_of(p) for p in el if _local(p.tag) == "rtept"]
            if len(line) >= 2:
                items.append((_text(el, "name"), {}, [], [line], []))
        elif tag == "wpt":
            items.append((_text(el, "name"), {}, [], [], [pt_of(el)]))
    return _features_from(items, lambda x, y: (x, y))


_LON = ("lon", "long", "longitude", "lng", "x_lon", "lon_dd", "longitude_dd")
_LAT = ("lat", "latitude", "y_lat", "lat_dd", "latitude_dd")
_EAST = ("x", "e", "east", "easting", "eastings", "x_coord", "xcoord", "point_x")
_NORTH = ("y", "n", "north", "northing", "northings", "y_coord", "ycoord", "point_y")
_GROUP = ("group", "line", "route", "path", "polygon", "poly", "block", "area", "aoi", "part", "feature", "segment",
          "line_id", "route_id", "block_id", "group_id", "polygon_id", "path_id", "aoi_id", "layer")


def _decode(data):
    if data[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return data.decode("utf-16")
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError:
        return data.decode("cp1252", "replace")


def read_csv_bytes(data, name, projected_crs="EPSG:3440"):
    """Boundary or centre-line points, in file order. Columns are found by their names (lon/lat,
    or x/y / easting/northing); without a header the first two numeric columns are taken as
    x, y. Values that fit degrees are WGS 84 lon/lat, others are read in projected_crs.
    A column such as 'block' or 'route' with repeated values splits the points into features.
    A group whose last point repeats its first is an area; an open group is a line (route)."""
    text = _decode(data)
    sample = text[:4000]
    try:
        dialect = csv.Sniffer().sniff(sample, delimiters=",;\t|")
    except csv.Error:
        dialect = csv.excel
    rows = [r for r in csv.reader(io.StringIO(text), dialect) if any(c.strip() for c in r)]
    if not rows:
        raise ReadError("%s is empty" % name)

    def num(v):
        try:
            return float(v.strip().replace(" ", ""))
        except ValueError:
            return None
    head = [c.strip().lower().replace(" ", "_") for c in rows[0]]
    has_header = sum(num(c) is None for c in rows[0]) >= max(1, len(rows[0]) // 2)
    body = rows[1:] if has_header else rows
    if not body:
        raise ReadError("%s: no data rows found" % name)
    ix = iy = None
    swap_hint = False
    if has_header:
        for keys in ((_LON, _LAT), (_EAST, _NORTH)):
            a = next((i for i, h in enumerate(head) if h in keys[0]), None)
            b = next((i for i, h in enumerate(head) if h in keys[1]), None)
            if a is not None and b is not None:
                ix, iy = a, b
                break
    if ix is None:
        max_cols = max(len(r) for r in body[:50])
        numeric = []
        for i in range(max_cols):
            vals = [r[i] for r in body[:50] if i < len(r) and r[i].strip()]
            if vals and all(num(v) is not None for v in vals):
                numeric.append(i)
        if len(numeric) < 2:
            raise ReadError("%s: no coordinate columns found (name them lon/lat or x/y, easting/northing)" % name)
        ix, iy = numeric[0], numeric[1]
        swap_hint = True
    ig = None
    if has_header:
        for i, h in enumerate(head):
            if h in _GROUP and i not in (ix, iy):
                vals = [r[i].strip() for r in body if i < len(r)]
                if len(set(vals)) < len(vals):
                    ig = i
                    break
    pts = []
    for r in body:
        if max(ix, iy) >= len(r):
            continue
        x, y = num(r[ix]), num(r[iy])
        if x is None or y is None:
            continue
        pts.append((x, y, r[ig].strip() if ig is not None and ig < len(r) else "", r))
    if not pts:
        raise ReadError("%s: no coordinates read" % name)
    geographic = all(abs(x) <= 180 and abs(y) <= 90 for x, y, _, _ in pts)
    if not geographic and swap_hint and all(abs(x) <= 90 and abs(y) <= 180 for x, y, _, _ in pts) and any(abs(y) > 90 for _, y, _, _ in pts):
        pts = [(y, x, g, r) for x, y, g, r in pts]
        ix, iy = iy, ix
        geographic = True
    c = crsmod.WGS84_GEO if geographic else (crsmod.from_text(projected_crs) or crsmod.by_epsg(3440))
    tr = _transform_for(c)
    groups = {}
    for x, y, g, r in pts:
        groups.setdefault(g, []).append((x, y, r))
    items = []
    for g, members in groups.items():
        coords = [[x, y] for x, y, _ in members]
        closed = len(coords) >= 4 and coords[0] == coords[-1]
        attrs = {"points": str(len(coords))}
        if ig is not None:
            attrs[rows[0][ig].strip()] = g
        if closed or (len(coords) >= 3 and ig is None and not _looks_open(coords)):
            items.append((g, attrs, [[_open_ring(coords)]], [], []))
        elif len(coords) >= 2:
            items.append((g, attrs, [], [coords], []))
        else:
            items.append((g, attrs, [], [], coords))
    feats = _features_from(items, tr)
    notes = [["info", "%d points read from columns '%s' and '%s'%s, in %s." % (
        len(pts), rows[0][ix] if has_header else "column %d" % (ix + 1), rows[0][iy] if has_header else "column %d" % (iy + 1),
        (", grouped by '%s'" % rows[0][ig]) if ig is not None else "", c.label)]]
    return c, feats, notes


def _looks_open(coords):
    """An unclosed point list is a route rather than a boundary when its ends are far apart
    compared with its length. The corners of a rectangle listed without repeating the first
    (ends a third of the length apart) stay an area; a straight or bent route does not."""
    def d(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])
    length = sum(d(a, b) for a, b in zip(coords, coords[1:]))
    return length > 0 and d(coords[0], coords[-1]) > 0.5 * length


# ---- entry points ----------------------------------------------------------------------------------
def read_bytes(data, name, sidecars=None, projected_crs="EPSG:3440"):
    """Read one file given as bytes. sidecars: {".dbf": bytes, ".prj": bytes, ".cpg": bytes} for a
    shapefile. Returns a list of (layer name, format, Crs or None, features, notes)."""
    low = name.lower()
    sidecars = sidecars or {}
    if low.endswith(".kmz") or (low.endswith(".kml") and data[:4] == b"PK\x03\x04"):
        f, n = read_kmz_bytes(data, name)
        return [(name, "KMZ", crsmod.WGS84_GEO, f, n)]
    if low.endswith(".kml"):
        f, n = read_kml_bytes(data, name)
        return [(name, "KML", crsmod.WGS84_GEO, f, n)]
    if low.endswith(".shp"):
        if not sidecars.get(".prj"):
            note = [["warning", "No .prj file next to the shapefile: coordinates are taken as WGS 84 lon/lat."]]
        else:
            note = []
        c, f = read_shp_bytes(data, sidecars.get(".dbf", b""), (sidecars.get(".prj") or b"").decode("latin-1"),
                              (sidecars.get(".cpg") or b"").decode("latin-1"), name)
        if not sidecars.get(".dbf"):
            note.append(["info", "No .dbf file next to the shapefile: features have no names."])
        return [(name, "Shapefile", c or crsmod.WGS84_GEO, f, note)]
    if low.endswith(".zip"):
        return _shp_from_zip(data, name, projected_crs)
    if low.endswith((".geojson", ".json")):
        c, f = read_geojson_bytes(data, name)
        return [(name, "GeoJSON", c or crsmod.WGS84_GEO, f, [])]
    if low.endswith(".gpkg"):
        return [("%s: %s" % (name, t), "GeoPackage", c, f, []) for t, c, f in read_gpkg_bytes(data, name)]
    if low.endswith(".gpx"):
        return [(name, "GPX", crsmod.WGS84_GEO, read_gpx_bytes(data, name), [])]
    if low.endswith((".csv", ".txt")):
        c, f, n = read_csv_bytes(data, name, projected_crs)
        return [(name, "CSV", c, f, n)]
    raise ReadError("%s: unsupported file type (use KML, KMZ, SHP, ZIP, GeoJSON, GPKG, GPX or CSV)" % name)


def read_path(path, projected_crs="EPSG:3440"):
    p = Path(path)
    try:
        if p.suffix.lower() == ".gpkg":
            return [("%s: %s" % (p.name, t), "GeoPackage", c, f, []) for t, c, f in read_gpkg_path(str(p), p.name)]
        data = p.read_bytes()
    except OSError as exc:
        raise ReadError("cannot read %s: %s" % (p.name, exc.strerror or exc))
    side = {}
    if p.suffix.lower() == ".shp":
        for ext in (".dbf", ".prj", ".cpg"):
            for cand in (p.with_suffix(ext), p.with_suffix(ext.upper())):
                if cand.is_file():
                    side[ext] = cand.read_bytes()
                    break
    return read_bytes(data, p.name, side, projected_crs)


def to_json(layers, path=""):
    """The reader output for the page."""
    out = []
    for name, fmt, c, feats, notes in layers:
        out.append({"name": name, "path": path, "format": fmt, "crs": c.label if c else "WGS 84 (lat/lon)",
                    "crsCode": c.code if c else "EPSG:4326", "features": feats, "notes": notes})
    return out
