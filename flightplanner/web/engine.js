/* Flight Planner engine: geodesy, polygon geometry, segmentation of an area of interest into
   flight blocks, ground control (GCP / QC) distribution, RTK base suggestions and flight-time
   estimates. Plain JavaScript with no dependencies: it runs in the page's worker and in node
   for the tests (module.exports).

   Frames. Inputs are WGS 84 lon/lat. Every part of a feature is planned in its own local
   transverse Mercator frame (central meridian through the part, scale 1, origin at its
   centre), so distances and areas are true metres. Segmentation works in a "zone frame": the
   part frame turned by the cut angle, so that every cut is axis-aligned (u = along the strips,
   v = across them). Cut coordinates are then exact numbers, which lets pieces be merged again
   exactly along their shared cut lines (dissolve).

   Polygons are arrays of rings, ring = array of [x, y], open (no closing vertex); the outer
   ring is counter-clockwise and holes clockwise. */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.FPEngine = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  // ============================================================================================
  // Geodesy: transverse Mercator (Krueger series to n^6, Karney 2011) and the PSD93 datum shift,
  // ported from the PSHD93 Converter (validated against Leica Geo Office / Infinity).
  // ============================================================================================
  const D2R = Math.PI / 180, R2D = 180 / Math.PI, ARCSEC = Math.PI / (180 * 3600);

  function ellipsoid(a, invf) {
    const f = 1 / invf, e2 = f * (2 - f);
    return { a, f, b: a * (1 - f), e2, ep2: e2 / (1 - e2), e: Math.sqrt(e2) };
  }
  const WGS84 = ellipsoid(6378137, 298.257223563);
  const GRS80 = ellipsoid(6378137, 298.257222101);
  const CLARKE80 = ellipsoid(6378249.145, 293.465);

  function TM(ell, lon0, k0 = 0.9996, fe = 500000, fn = 0) {
    const n = ell.f / (2 - ell.f), n2 = n * n, n3 = n2 * n, n4 = n3 * n, n5 = n4 * n, n6 = n5 * n;
    const A = ell.a / (1 + n) * (1 + n2 / 4 + n4 / 64 + n6 / 256);
    const k0A = k0 * A;
    const alpha = [
      n / 2 - 2 * n2 / 3 + 5 * n3 / 16 + 41 * n4 / 180 - 127 * n5 / 288 + 7891 * n6 / 37800,
      13 * n2 / 48 - 3 * n3 / 5 + 557 * n4 / 1440 + 281 * n5 / 630 - 1983433 * n6 / 1935360,
      61 * n3 / 240 - 103 * n4 / 140 + 15061 * n5 / 26880 + 167603 * n6 / 181440,
      49561 * n4 / 161280 - 179 * n5 / 168 + 6601661 * n6 / 7257600,
      34729 * n5 / 80640 - 3418889 * n6 / 1995840,
      212378941 * n6 / 319334400];
    const beta = [
      n / 2 - 2 * n2 / 3 + 37 * n3 / 96 - n4 / 360 - 81 * n5 / 512 + 96199 * n6 / 604800,
      n2 / 48 + n3 / 15 - 437 * n4 / 1440 + 46 * n5 / 105 - 1118711 * n6 / 3870720,
      17 * n3 / 480 - 37 * n4 / 840 - 209 * n5 / 4480 + 5569 * n6 / 90720,
      4397 * n4 / 161280 - 11 * n5 / 504 - 830251 * n6 / 7257600,
      4583 * n5 / 161280 - 108847 * n6 / 3991680,
      20648693 * n6 / 638668800];
    const e = ell.e, e2m = 1 - ell.e2;
    const wrap180 = d => (((d + 180) % 360) + 360) % 360 - 180;
    function tauPrime(tau) {
      const tau1 = Math.hypot(1, tau);
      const arg = Math.max(-0.999999999999, Math.min(0.999999999999, e * tau / tau1));
      const sig = Math.sinh(e * Math.atanh(arg));
      return Math.hypot(1, sig) * tau - sig * tau1;
    }
    return {
      lon0, k0, fe, fn, ell,
      fwd(lon, lat) {                       // -> [easting, northing]
        const lam = wrap180(lon - lon0) * D2R;
        const clat = Math.max(-89.999999, Math.min(89.999999, lat));
        const tau = Math.tan(clat * D2R), taup = tauPrime(tau);
        const xip = Math.atan2(taup, Math.cos(lam));
        const etap = Math.asinh(Math.sin(lam) / Math.hypot(taup, Math.cos(lam)));
        let xi = xip, eta = etap;
        for (let j = 1; j <= 6; j++) {
          xi += alpha[j - 1] * Math.sin(2 * j * xip) * Math.cosh(2 * j * etap);
          eta += alpha[j - 1] * Math.cos(2 * j * xip) * Math.sinh(2 * j * etap);
        }
        return [fe + k0A * eta, fn + k0A * xi];
      },
      inv(E, N) {                           // -> [lon, lat]
        const xi = (N - fn) / k0A, eta = (E - fe) / k0A;
        let xip = xi, etap = eta;
        for (let j = 1; j <= 6; j++) {
          xip -= beta[j - 1] * Math.sin(2 * j * xi) * Math.cosh(2 * j * eta);
          etap -= beta[j - 1] * Math.cos(2 * j * xi) * Math.sinh(2 * j * eta);
        }
        const taup = Math.sin(xip) / Math.hypot(Math.sinh(etap), Math.cos(xip));
        const lam = Math.atan2(Math.sinh(etap), Math.cos(xip));
        let tau = taup / e2m;
        for (let i = 0; i < 6; i++) {
          const tp = tauPrime(tau);
          const dt = (taup - tp) * (1 + e2m * tau * tau) / (e2m * Math.hypot(1, tau) * Math.hypot(1, tp));
          tau += dt;
          if (Math.abs(dt) < 1.5e-9 * Math.max(1, Math.abs(taup))) break;
        }
        return [wrap180(lon0 + lam * R2D), Math.atan(tau) * R2D];
      },
    };
  }

  function geoToEcef(lon, lat, h, ell) {
    const p = lat * D2R, l = lon * D2R, s = Math.sin(p), c = Math.cos(p);
    const N = ell.a / Math.sqrt(1 - ell.e2 * s * s);
    return [(N + h) * c * Math.cos(l), (N + h) * c * Math.sin(l), (N * (1 - ell.e2) + h) * s];
  }
  function ecefToGeo(x, y, z, ell) {
    const { a, b, e2, ep2 } = ell, p = Math.hypot(x, y);
    let u = Math.atan2(z * a, p * b), phi = 0;
    for (let i = 0; i < 4; i++) {
      phi = Math.atan2(z + ep2 * b * Math.sin(u) ** 3, p - e2 * a * Math.cos(u) ** 3);
      u = Math.atan2((1 - ell.f) * Math.sin(phi), Math.cos(phi));
    }
    return [Math.atan2(y, x) * R2D, phi * R2D];
  }
  function helmert(tx, ty, tz, rx, ry, rz, dsPpm) {
    const m = 1 + dsPpm * 1e-6;
    rx *= ARCSEC; ry *= ARCSEC; rz *= ARCSEC;
    const cx = Math.cos(rx), sx = Math.sin(rx), cy = Math.cos(ry), sy = Math.sin(ry), cz = Math.cos(rz), sz = Math.sin(rz);
    const r = [[cy * cz, cx * sz + sx * sy * cz, sx * sz - cx * sy * cz],
      [-cy * sz, cx * cz - sx * sy * sz, sx * cz + cx * sy * sz],
      [sy, -sx * cy, cx * cy]];
    return {
      fwd(x, y, z) { return [tx + m * (r[0][0] * x + r[0][1] * y + r[0][2] * z), ty + m * (r[1][0] * x + r[1][1] * y + r[1][2] * z), tz + m * (r[2][0] * x + r[2][1] * y + r[2][2] * z)]; },
      inv(x, y, z) {
        const dx = x - tx, dy = y - ty, dz = z - tz;
        return [(r[0][0] * dx + r[1][0] * dy + r[2][0] * dz) / m, (r[0][1] * dx + r[1][1] * dy + r[2][1] * dz) / m, (r[0][2] * dx + r[1][2] * dy + r[2][2] * dz) / m];
      },
    };
  }
  const PSD93 = helmert(180.624, 225.516, -173.919, -0.80970, -1.89755, 8.33604, -16.71006);
  function wgs84ToPsd93(lon, lat) { return ecefToGeo(...PSD93.fwd(...geoToEcef(lon, lat, 0, WGS84)), CLARKE80); }
  function psd93ToWgs84(lon, lat) { return ecefToGeo(...PSD93.inv(...geoToEcef(lon, lat, 0, CLARKE80)), WGS84); }

  const utmZone = lon => Math.max(1, Math.min(60, Math.floor((lon + 180) / 6) + 1));
  const TM_CACHE = new Map();
  function tmFor(key, make) { let t = TM_CACHE.get(key); if (!t) { t = make(); TM_CACHE.set(key, t); } return t; }

  /* Output systems for point lists. key: 'psd93-utm40' | 'psd93-utm39' | 'ongd17-utm39|40|41' |
     'ongd14-utm39|40' | 'etrs89-utmNN' | 'nad83-utmNN' | 'gda2020-mgaNN' | 'wgs84-utm' |
     'wgs84-utmNN[n|s]' | 'wgs84-geo'. Returns {key, label, short, code, projected, fwd(lon, lat), inv(x, y)}. */
  function outputCrs(key, lonHint = 57, latHint = 22) {
    if (key === 'psd93-utm40' || key === 'psd93-utm39') {
      const z = key === 'psd93-utm39' ? 39 : 40;
      const tm = tmFor('psd' + z, () => TM(CLARKE80, z * 6 - 183));
      return { key, label: `PSD93 / UTM zone ${z}N`, short: `PSD93 UTM ${z}N`, code: 'EPSG:' + (3400 + z), projected: true,
        fwd: (lon, lat) => { const p = wgs84ToPsd93(lon, lat); return tm.fwd(p[0], p[1]); },
        inv: (x, y) => { const g = tm.inv(x, y), w = psd93ToWgs84(g[0], g[1]); return [w[0], w[1]]; } };
    }
    const mOngd17 = /^ongd17-utm(39|40|41)$/i.exec(key);
    if (mOngd17) {
      const z = +mOngd17[1];
      const tm = tmFor('ongd17_' + z, () => TM(GRS80, z * 6 - 183));
      return { key, label: `ONGD17 / UTM zone ${z}N`, short: `ONGD17 UTM ${z}N`, code: 'EPSG:' + (9256 + z), projected: true,
        fwd: (lon, lat) => tm.fwd(lon, lat), inv: (x, y) => tm.inv(x, y) };
    }
    const mOngd14 = /^ongd14-utm(39|40)$/i.exec(key);
    if (mOngd14) {
      const z = +mOngd14[1];
      const tm = tmFor('ongd14_' + z, () => TM(GRS80, z * 6 - 183));
      return { key, label: `ONGD14 / UTM zone ${z}N`, short: `ONGD14 UTM ${z}N`, code: 'EPSG:' + (7335 + z), projected: true,
        fwd: (lon, lat) => tm.fwd(lon, lat), inv: (x, y) => tm.inv(x, y) };
    }
    const mEtrs = /^etrs89-utm(\d{1,2})n?$/i.exec(key);
    if (mEtrs && +mEtrs[1] >= 28 && +mEtrs[1] <= 38) {
      const z = +mEtrs[1];
      const tm = tmFor('etrs_' + z, () => TM(GRS80, z * 6 - 183));
      return { key, label: `ETRS89 / UTM zone ${z}N`, short: `ETRS89 UTM ${z}N`, code: 'EPSG:' + (25800 + z), projected: true,
        fwd: (lon, lat) => tm.fwd(lon, lat), inv: (x, y) => tm.inv(x, y) };
    }
    const mNad = /^nad83-utm(\d{1,2})n?$/i.exec(key);
    if (mNad && +mNad[1] >= 1 && +mNad[1] <= 23) {
      const z = +mNad[1];
      const tm = tmFor('nad_' + z, () => TM(GRS80, z * 6 - 183));
      return { key, label: `NAD83 / UTM zone ${z}N`, short: `NAD83 UTM ${z}N`, code: 'EPSG:' + (26900 + z), projected: true,
        fwd: (lon, lat) => tm.fwd(lon, lat), inv: (x, y) => tm.inv(x, y) };
    }
    const mGda = /^gda2020-mga(\d{1,2})s?$/i.exec(key);
    if (mGda && +mGda[1] >= 49 && +mGda[1] <= 56) {
      const z = +mGda[1];
      const tm = tmFor('gda_' + z, () => TM(GRS80, z * 6 - 183, 0.9996, 500000, 10000000));
      return { key, label: `GDA2020 / MGA zone ${z}`, short: `GDA2020 MGA ${z}`, code: 'EPSG:' + (7800 + z), projected: true,
        fwd: (lon, lat) => tm.fwd(lon, lat), inv: (x, y) => tm.inv(x, y) };
    }
    if (key === 'wgs84-geo') return { key, label: 'WGS 84 (lat/lon)', short: 'WGS 84', code: 'EPSG:4326', projected: false, fwd: (lon, lat) => [lon, lat], inv: (x, y) => [x, y] };
    const m = /^wgs84-utm(\d+)([ns])?$/i.exec(key);
    const z = m ? Math.max(1, Math.min(60, +m[1])) : utmZone(lonHint);
    const south = m && m[2] ? m[2].toLowerCase() === 's' : latHint < 0;
    const hemi = south ? 'S' : 'N';
    const tm = tmFor('w' + z + hemi, () => TM(WGS84, z * 6 - 183, 0.9996, 500000, south ? 10000000 : 0));
    return { key, label: `WGS 84 / UTM zone ${z}${hemi}`, short: `WGS 84 UTM ${z}${hemi}`, code: 'EPSG:' + ((south ? 32700 : 32600) + z), projected: true,
      fwd: (lon, lat) => tm.fwd(lon, lat), inv: (x, y) => { const g = tm.inv(x, y); return [g[0], g[1]]; } };
  }

  function crsItem(key, lon = 57, lat = 22) {
    const c = outputCrs(key, lon, lat);
    return { key, code: c.code, label: `${c.label} (${c.code})`, short: c.short };
  }

  function recommendCrs(lon, lat) {
    const z = utmZone(lon);
    const hemi = lat < 0 ? 's' : 'n';
    const cm = z * 6 - 183;
    let neighbor = lon >= cm ? Math.min(60, z + 1) : Math.max(1, z - 1);
    if (neighbor === z) neighbor = z === 1 ? 2 : z - 1;
    let region, topKeys, otherKeys;
    if (lon >= 51.5 && lon <= 60.5 && lat >= 16.0 && lat <= 26.8) {
      if (lon >= 54.0) {
        region = 'Oman (UTM 40N)';
        topKeys = ['psd93-utm40', 'ongd17-utm40', 'wgs84-utm40n'];
        otherKeys = ['psd93-utm39', 'ongd17-utm39', 'wgs84-utm39n', 'wgs84-utm'];
      } else {
        region = 'Oman (UTM 39N)';
        topKeys = ['psd93-utm39', 'ongd17-utm39', 'wgs84-utm39n'];
        otherKeys = ['psd93-utm40', 'ongd17-utm40', 'wgs84-utm40n', 'wgs84-utm'];
      }
    } else if (lon >= -10.5 && lon <= 32.0 && lat >= 35.0 && lat <= 71.5 && z >= 28 && z <= 38) {
      region = `Europe (UTM ${z}N)`;
      topKeys = [`etrs89-utm${z}`, `wgs84-utm${z}n`, `wgs84-utm${neighbor}n`];
      otherKeys = ['wgs84-utm'];
    } else if (lon >= -168.0 && lon <= -52.0 && lat >= 24.0 && lat <= 72.0 && z >= 1 && z <= 23) {
      region = `North America (UTM ${z}N)`;
      topKeys = [`nad83-utm${z}`, `wgs84-utm${z}n`, `wgs84-utm${neighbor}n`];
      otherKeys = ['wgs84-utm'];
    } else if (lon >= 112.0 && lon <= 154.0 && lat >= -44.0 && lat <= -10.0 && z >= 49 && z <= 56) {
      region = `Australia (MGA ${z})`;
      topKeys = [`gda2020-mga${z}`, `wgs84-utm${z}s`, `wgs84-utm${neighbor}s`];
      otherKeys = ['wgs84-utm'];
    } else {
      region = `Global (UTM ${z}${hemi.toUpperCase()})`;
      topKeys = [`wgs84-utm${z}${hemi}`, `wgs84-utm${neighbor}${hemi}`, 'wgs84-utm'];
      otherKeys = ['psd93-utm40', 'ongd17-utm40'];
    }
    return {
      region,
      top: topKeys.map(k => crsItem(k, lon, lat)),
      others: otherKeys.map(k => crsItem(k, lon, lat)),
    };
  }

  /* A local metric frame centred on (lon0, lat0): true scale, x east, y north. */
  function localFrame(lon0, lat0) {
    const tm = TM(WGS84, lon0, 1, 0, 0);
    const [x0, y0] = tm.fwd(lon0, lat0);
    return {
      lon0, lat0,
      fwd: (lon, lat) => { const p = tm.fwd(lon, lat); return [p[0] - x0, p[1] - y0]; },
      inv: (x, y) => tm.inv(x + x0, y + y0),
    };
  }

  // ============================================================================================
  // Planar basics
  // ============================================================================================
  function ringArea(r) {
    let s = 0;
    for (let i = 0, n = r.length, j = n - 1; i < n; j = i++) s += r[j][0] * r[i][1] - r[i][0] * r[j][1];
    return s / 2;
  }
  const polyArea = P => P.reduce((s, r) => s + ringArea(r), 0);
  /* True when two non-adjacent edges of the polygon's rings properly cross (bowtie / figure-eight).
     Sweep over x so ordinary AOIs with thousands of vertices stay fast. */
  function selfCrosses(P) {
    const E = [];
    P.forEach((r, ri) => {
      const n = r.length;
      for (let k = 0; k < n; k++) { const a = r[k], b = r[(k + 1) % n]; E.push({ ri, k, n, a, b, x0: Math.min(a[0], b[0]), x1: Math.max(a[0], b[0]) }); }
    });
    E.sort((u, v) => u.x0 - v.x0);
    const orient = (p, q, s) => (q[0] - p[0]) * (s[1] - p[1]) - (q[1] - p[1]) * (s[0] - p[0]);
    const active = [];
    for (const e of E) {
      for (let j = active.length - 1; j >= 0; j--) if (active[j].x1 < e.x0) { active[j] = active[active.length - 1]; active.pop(); }
      const ey0 = Math.min(e.a[1], e.b[1]), ey1 = Math.max(e.a[1], e.b[1]);
      for (const f of active) {
        if (f.ri === e.ri && (Math.abs(f.k - e.k) === 1 || Math.abs(f.k - e.k) === e.n - 1)) continue;
        if (ey1 < Math.min(f.a[1], f.b[1]) || Math.max(f.a[1], f.b[1]) < ey0) continue;
        const d1 = orient(e.a, e.b, f.a), d2 = orient(e.a, e.b, f.b), d3 = orient(f.a, f.b, e.a), d4 = orient(f.a, f.b, e.b);
        if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return true;
      }
      active.push(e);
    }
    return false;
  }
  const multiArea = Ps => Ps.reduce((s, P) => s + polyArea(P), 0);

  function cleanLine(r, eps = 1e-9) {
    const out = [];
    for (const p of r) {
      const q = out[out.length - 1];
      if (!q || Math.abs(p[0] - q[0]) > eps || Math.abs(p[1] - q[1]) > eps) out.push(p);
    }
    return out;
  }
  function cleanRing(r, eps = 1e-9) {
    const out = cleanLine(r, eps);
    while (out.length > 1 && Math.abs(out[0][0] - out[out.length - 1][0]) <= eps && Math.abs(out[0][1] - out[out.length - 1][1]) <= eps) out.pop();
    return out;
  }
  /* outer CCW, holes CW, degenerate rings dropped */
  function normalize(P) {
    if (!P || !P.length) return [];
    const out = [];
    for (let i = 0; i < P.length; i++) {
      let r = cleanRing(P[i]);
      if (r.length < 3) { if (i === 0) return []; continue; }
      const a = ringArea(r);
      if (Math.abs(a) < 1e-12) { if (i === 0) return []; continue; }
      if ((i === 0) !== (a > 0)) r = r.slice().reverse();
      out.push(r);
    }
    return out.length && ringArea(out[0]) > 0 ? out : [];
  }

  function bbox(P) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const p of P[0]) { if (p[0] < x0) x0 = p[0]; if (p[0] > x1) x1 = p[0]; if (p[1] < y0) y0 = p[1]; if (p[1] > y1) y1 = p[1]; }
    return [x0, y0, x1, y1];
  }
  function polySpan(P) {
    if (!P || !P.length || !P[0].length) return 1;
    const b = bbox(P);
    return Math.max(b[2] - b[0], b[3] - b[1], 1e-9);
  }
  function bboxMulti(Ps) {
    let b = [Infinity, Infinity, -Infinity, -Infinity];
    for (const P of Ps) { const c = bbox(P); b = [Math.min(b[0], c[0]), Math.min(b[1], c[1]), Math.max(b[2], c[2]), Math.max(b[3], c[3])]; }
    return b;
  }
  function inRing(pt, r) {
    const x = pt[0], y = pt[1];
    let c = false;
    for (let i = 0, n = r.length, j = n - 1; i < n; j = i++) {
      const xi = r[i][0], yi = r[i][1], xj = r[j][0], yj = r[j][1];
      if ((yi > y) !== (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) c = !c;
    }
    return c;
  }
  function inPoly(pt, P) {
    if (!inRing(pt, P[0])) return false;
    for (let i = 1; i < P.length; i++) if (inRing(pt, P[i])) return false;
    return true;
  }
  function segDist2(p, a, b) {
    const dx = b[0] - a[0], dy = b[1] - a[1], L = dx * dx + dy * dy;
    let t = L ? ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    const x = a[0] + t * dx - p[0], y = a[1] + t * dy - p[1];
    return x * x + y * y;
  }
  function boundaryDist(p, P) {
    let d = Infinity;
    for (const r of P) for (let i = 0, n = r.length, j = n - 1; i < n; j = i++) { const q = segDist2(p, r[j], r[i]); if (q < d) d = q; }
    return Math.sqrt(d);
  }
  /* signed distance: positive inside */
  function sdist(p, P) { const d = boundaryDist(p, P); return inPoly(p, P) ? d : -d; }

  function rotatePoly(P, ang) {           // into a frame turned by ang: u = x cos + y sin, v = -x sin + y cos
    const c = Math.cos(ang), s = Math.sin(ang);
    return P.map(r => r.map(p => [p[0] * c + p[1] * s, -p[0] * s + p[1] * c]));
  }
  const unrotatePt = (p, ang) => { const c = Math.cos(ang), s = Math.sin(ang); return [p[0] * c - p[1] * s, p[0] * s + p[1] * c]; };
  const unrotatePoly = (P, ang) => { const c = Math.cos(ang), s = Math.sin(ang); return P.map(r => r.map(p => [p[0] * c - p[1] * s, p[0] * s + p[1] * c])); };

  function centroid(P) {
    let A = 0, cx = 0, cy = 0;
    for (const r of P) for (let i = 0, n = r.length, j = n - 1; i < n; j = i++) {
      const f = r[j][0] * r[i][1] - r[i][0] * r[j][1];
      A += f; cx += (r[j][0] + r[i][0]) * f; cy += (r[j][1] + r[i][1]) * f;
    }
    return Math.abs(A) > 1e-18 ? [cx / (3 * A), cy / (3 * A)] : P[0][0].slice();
  }
  /* A point well inside P: the middle of the longest horizontal chord through a few levels. */
  function interiorPoint(P) {
    const b = bbox(P), spanY = b[3] - b[1], eps = Math.max(1e-11, spanY * 1e-9);
    let best = null, bestLen = -1;
    for (const f of [0.5, 0.3, 0.7, 0.15, 0.85, 0.4, 0.6]) {
      const y = b[1] + spanY * f + eps;
      const xs = [];
      for (const r of P) for (let i = 0, n = r.length, j = n - 1; i < n; j = i++) {
        const a = r[j], c = r[i];
        if ((a[1] > y) !== (c[1] > y)) xs.push(a[0] + (y - a[1]) * (c[0] - a[0]) / (c[1] - a[1]));
      }
      xs.sort((p, q) => p - q);
      for (let k = 0; k + 1 < xs.length; k += 2) if (xs[k + 1] - xs[k] > bestLen) { bestLen = xs[k + 1] - xs[k]; best = [(xs[k] + xs[k + 1]) / 2, y]; }
    }
    return best || centroid(P);
  }

  // convex hull (monotone chain) and minimum-area rectangle (rotating calipers over hull edges)
  function hull(pts) {
    const sorted = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const p = [];
    for (const q of sorted) {
      const last = p[p.length - 1];
      if (!last || q[0] !== last[0] || q[1] !== last[1]) p.push(q);
    }
    if (p.length < 3) return p;
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], hi = [];
    for (const q of p) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
    for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (hi.length >= 2 && cr(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop(); hi.push(q); }
    lo.pop(); hi.pop();
    return lo.concat(hi);
  }
  /* {ang (radians, 0..pi), w (along ang), h, area} of the minimum-area rectangle */
  function minRect(P) {
    const h = hull(P[0]);
    let best = null;
    for (let i = 0; i < h.length; i++) {
      const a = h[i], b = h[(i + 1) % h.length];
      const ang = Math.atan2(b[1] - a[1], b[0] - a[0]);
      const c = Math.cos(ang), s = Math.sin(ang);
      let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
      for (const p of h) { const u = p[0] * c + p[1] * s, v = -p[0] * s + p[1] * c; if (u < u0) u0 = u; if (u > u1) u1 = u; if (v < v0) v0 = v; if (v > v1) v1 = v; }
      const area = (u1 - u0) * (v1 - v0);
      if (!best || area < best.area - 1e-12 * Math.max(1, area)) best = { ang: ((ang % Math.PI) + Math.PI) % Math.PI, w: u1 - u0, h: v1 - v0, area };
    }
    return best || { ang: 0, w: 0, h: 0, area: 0 };
  }
  /* extent of P along a direction ang (and across it) */
  function extentAt(P, ang) {
    const c = Math.cos(ang), s = Math.sin(ang);
    let u0 = Infinity, u1 = -Infinity, v0 = Infinity, v1 = -Infinity;
    for (const p of P[0]) { const u = p[0] * c + p[1] * s, v = -p[0] * s + p[1] * c; if (u < u0) u0 = u; if (u > u1) u1 = u; if (v < v0) v0 = v; if (v > v1) v1 = v; }
    return [u1 - u0, v1 - v0];
  }

  // ============================================================================================
  // Axis cuts. splitAxis cuts a polygon (holes allowed) by the line coord[axis] = c and returns
  // the pieces on each side, each a proper polygon (several when the line cuts it apart).
  // Points made on the line get exactly c, so neighbouring pieces share their cut edges
  // bit for bit. A line through a vertex is moved off it by a few micrometres.
  // ============================================================================================
  function nudge(P, axis, c) {
    const eps = Math.max(1e-9, polySpan(P) * 1e-10), step = 2.5 * eps;
    for (let k = 0; k < 24; k++) {
      let hit = false;
      for (const r of P) { for (const p of r) if (Math.abs(p[axis] - c) < eps) { hit = true; break; } if (hit) break; }
      if (!hit) return c;
      c += step;
    }
    return c;
  }

  function splitAxis(P, axis, c) {
    const span = polySpan(P);
    const areaEps = Math.max(1e-12, span * span * 1e-14);
    c = nudge(P, axis, c);
    const o = 1 - axis;
    const whole = [[], []];             // per side (0 = lo, 1 = hi): {ring, hole}
    const chains = [[], []];            // per side: {pts, s (start point), e (end point)}
    for (let ri = 0; ri < P.length; ri++) {
      const r = P[ri], n = r.length;
      const side = new Uint8Array(n);
      let nHi = 0;
      for (let i = 0; i < n; i++) if (r[i][axis] > c) { side[i] = 1; nHi++; }
      if (nHi === 0) { whole[0].push({ ring: r, hole: ri > 0 }); continue; }
      if (nHi === n) { whole[1].push({ ring: r, hole: ri > 0 }); continue; }
      const X = new Array(n);
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        if (side[i] !== side[j]) {
          const a = r[i], b = r[j], t = (c - a[axis]) / (b[axis] - a[axis]);
          const q = [0, 0]; q[axis] = c; q[o] = a[o] + t * (b[o] - a[o]);
          X[i] = q;
        }
      }
      let s = 0;
      while (side[s] === side[(s + 1) % n]) s++;
      let cur = { pts: [X[s]], s: X[s], side: side[(s + 1) % n] };
      for (let k = 1; k <= n; k++) {
        const i = (s + k) % n;
        cur.pts.push(r[i]);
        if (X[i]) {
          cur.pts.push(X[i]); cur.e = X[i];
          chains[cur.side].push(cur);
          if (k < n) cur = { pts: [X[i]], s: X[i], side: side[(i + 1) % n] };
        }
      }
    }
    const out = [];
    for (let sd = 0; sd < 2; sd++) {
      const dir = axis === 0 ? (sd === 0 ? 1 : -1) : (sd === 0 ? -1 : 1);
      const ch = chains[sd];
      const outers = [], holes = [];
      for (const w of whole[sd]) (w.hole ? holes : outers).push(w.ring);
      if (ch.length) {
        const ev = [];
        ch.forEach((q, k) => { ev.push({ key: dir * q.e[o], k, end: true }); ev.push({ key: dir * q.s[o], k, end: false }); });
        ev.sort((a, b) => a.key - b.key || (a.end ? -1 : 1));
        const next = new Array(ch.length).fill(-1);
        let ok = true;
        for (let i = 0; i < ev.length; i += 2) {
          if (!ev[i].end || ev[i + 1].end) { ok = false; break; }
          next[ev[i].k] = ev[i + 1].k;
        }
        if (!ok) {                       // invalid input: pair each end with the nearest start ahead
          next.fill(-1);
          const starts = ev.filter(e => !e.end), used = new Set();
          for (const e of ev.filter(e => e.end)) {
            let best = null;
            for (const st of starts) if (!used.has(st.k) && st.key >= e.key && (!best || st.key < best.key)) best = st;
            if (!best) for (const st of starts) if (!used.has(st.k) && (!best || st.key < best.key)) best = st;
            if (best) { used.add(best.k); next[e.k] = best.k; }
          }
        }
        const seen = new Uint8Array(ch.length);
        for (let k0 = 0; k0 < ch.length; k0++) {
          if (seen[k0]) continue;
          const ring = [];
          let k = k0, guard = 0;
          while (k >= 0 && !seen[k] && guard++ <= ch.length) { seen[k] = 1; for (const p of ch[k].pts) ring.push(p); k = next[k]; }
          const rr = cleanRing(ring, 0);
          if (rr.length >= 3) { const a = ringArea(rr); if (a > areaEps) outers.push(rr); else if (a < -areaEps) holes.push(rr); }
        }
      }
      out.push(assemble(outers, holes));
    }
    return { lo: out[0], hi: out[1], c };
  }
  function assemble(outers, holes) {
    const polys = outers.map(r => [r]);
    if (polys.length === 1) { for (const h of holes) polys[0].push(h); return polys; }
    for (const h of holes) {
      const t = interiorRingPoint(h);
      const owner = polys.find(P => inRing(t, P[0])) || polys.find(P => inRing(h[0], P[0]));
      if (owner) owner.push(h);
    }
    return polys;
  }
  function interiorRingPoint(r) {         // a point strictly inside a simple ring
    return interiorPoint([ringArea(r) > 0 ? r : r.slice().reverse()]);
  }

  /* area of P on the low side of coord[axis] = t (exact, from Green's theorem per edge) */
  function areaBelow(P, axis, t) {
    let s = 0;
    if (axis === 0) {
      for (const r of P) {
        const n = r.length;
        if (n < 3) continue;
        let ax = r[n - 1][0], ay = r[n - 1][1];
        for (let i = 0; i < n; i++) {
          const bx = r[i][0], by = r[i][1];
          const ea = ax < t, eb = bx < t;
          if (ea) {
            if (eb) s -= 0.5 * (ay + by) * (bx - ax);
            else { const my = ay + (t - ax) * (by - ay) / (bx - ax); s -= 0.5 * (ay + my) * (t - ax); }
          } else if (eb) {
            const my = ay + (t - ax) * (by - ay) / (bx - ax);
            s -= 0.5 * (my + by) * (bx - t);
          }
          ax = bx; ay = by;
        }
      }
    } else {
      for (const r of P) {
        const n = r.length;
        if (n < 3) continue;
        let ax = r[n - 1][0], ay = r[n - 1][1];
        for (let i = 0; i < n; i++) {
          const bx = r[i][0], by = r[i][1];
          const ea = ay < t, eb = by < t;
          if (ea) {
            if (eb) s += 0.5 * (ax + bx) * (by - ay);
            else { const mx = ax + (t - ay) * (bx - ax) / (by - ay); s += 0.5 * (ax + mx) * (t - ay); }
          } else if (eb) {
            const mx = ax + (t - ay) * (bx - ax) / (by - ay);
            s += 0.5 * (mx + bx) * (by - t);
          }
          ax = bx; ay = by;
        }
      }
    }
    return s;
  }
  /* Active-slab edge pruning + safeguarded secant/bisection (1e-12 relative accuracy in ~8-14 evals). */
  function cutAtArea(P, axis, target, lo, hi) {
    const span = Math.abs(hi - lo);
    if (span <= 0) return lo;
    const tol = Math.max(1e-11, span * 1e-12);
    const areaTol = Math.max(1e-12, Math.abs(target) * 1e-11);
    let baseArea = 0;
    let active = [];
    if (axis === 0) {
      for (const r of P) {
        const n = r.length;
        if (n < 3) continue;
        let ax = r[n - 1][0], ay = r[n - 1][1];
        for (let i = 0; i < n; i++) {
          const bx = r[i][0], by = r[i][1];
          if (ax <= lo && bx <= lo) baseArea -= 0.5 * (ay + by) * (bx - ax);
          else if (ax < hi || bx < hi) active.push(ax, ay, bx, by);
          ax = bx; ay = by;
        }
      }
    } else {
      for (const r of P) {
        const n = r.length;
        if (n < 3) continue;
        let ax = r[n - 1][0], ay = r[n - 1][1];
        for (let i = 0; i < n; i++) {
          const bx = r[i][0], by = r[i][1];
          if (ay <= lo && by <= lo) baseArea += 0.5 * (ax + bx) * (by - ay);
          else if (ay < hi || by < hi) active.push(ax, ay, bx, by);
          ax = bx; ay = by;
        }
      }
    }
    const evalArea = t => {
      let s = baseArea;
      if (axis === 0) {
        for (let i = 0; i < active.length; i += 4) {
          const ax = active[i], ay = active[i + 1], bx = active[i + 2], by = active[i + 3];
          const ea = ax < t, eb = bx < t;
          if (ea) {
            if (eb) s -= 0.5 * (ay + by) * (bx - ax);
            else { const my = ay + (t - ax) * (by - ay) / (bx - ax); s -= 0.5 * (ay + my) * (t - ax); }
          } else if (eb) {
            const my = ay + (t - ax) * (by - ay) / (bx - ax);
            s -= 0.5 * (my + by) * (bx - t);
          }
        }
      } else {
        for (let i = 0; i < active.length; i += 4) {
          const ax = active[i], ay = active[i + 1], bx = active[i + 2], by = active[i + 3];
          const ea = ay < t, eb = by < t;
          if (ea) {
            if (eb) s += 0.5 * (ax + bx) * (by - ay);
            else { const mx = ax + (t - ay) * (bx - ax) / (by - ay); s += 0.5 * (ax + mx) * (t - ay); }
          } else if (eb) {
            const mx = ax + (t - ay) * (bx - ax) / (by - ay);
            s += 0.5 * (mx + bx) * (by - t);
          }
        }
      }
      return s;
    };
    let fLo = evalArea(lo) - target;
    if (fLo >= 0) return lo;
    let fHi = evalArea(hi) - target;
    if (fHi <= 0) return hi;
    for (let it = 0; it < 56; it++) {
      const width = hi - lo;
      if (width <= tol) break;
      let mid;
      if (it % 3 !== 2 && fHi > fLo) {
        const st = lo + width * (-fLo) / (fHi - fLo);
        const margin = 0.05 * width;
        mid = st > lo + margin && st < hi - margin ? st : 0.5 * (lo + hi);
      } else mid = 0.5 * (lo + hi);
      const fMid = evalArea(mid) - target;
      if (Math.abs(fMid) <= areaTol) return mid;
      if (fMid < 0) { lo = mid; fLo = fMid; } else { hi = mid; fHi = fMid; }
      if ((it === 4 || it === 10 || it === 18) && active.length > 64) {
        const nxt = [];
        if (axis === 0) {
          for (let i = 0; i < active.length; i += 4) {
            const ax = active[i], ay = active[i + 1], bx = active[i + 2], by = active[i + 3];
            if (ax <= lo && bx <= lo) baseArea -= 0.5 * (ay + by) * (bx - ax);
            else if (ax < hi || bx < hi) nxt.push(ax, ay, bx, by);
          }
        } else {
          for (let i = 0; i < active.length; i += 4) {
            const ax = active[i], ay = active[i + 1], bx = active[i + 2], by = active[i + 3];
            if (ay <= lo && by <= lo) baseArea += 0.5 * (ax + bx) * (by - ay);
            else if (ay < hi || by < hi) nxt.push(ax, ay, bx, by);
          }
        }
        active = nxt;
      }
    }
    return 0.5 * (lo + hi);
  }

  // ============================================================================================
  // Dissolve: merge pieces that came from the same polygon by axis-aligned cuts. Opposite edges
  // on the same cut line cancel (interval by interval); what is left is chained into rings.
  // ============================================================================================
  function dissolve(polys) {
    const H = new Map(), V = new Map(), other = [];
    for (const P of polys) for (const r of P) for (let i = 0, n = r.length; i < n; i++) {
      const a = r[i], b = r[(i + 1) % n];
      if (a[1] === b[1]) { let L = H.get(a[1]); if (!L) H.set(a[1], L = []); L.push([a[0], b[0]]); }
      else if (a[0] === b[0]) { let L = V.get(a[0]); if (!L) V.set(a[0], L = []); L.push([a[1], b[1]]); }
      else other.push([a, b]);
    }
    const edges = other;
    const emit = (map, mk) => {
      for (const [c, L] of map) {
        if (L.length === 1) { edges.push([mk(c, L[0][0]), mk(c, L[0][1])]); continue; }
        const ts = [...new Set(L.flatMap(e => e))].sort((p, q) => p - q);
        for (let k = 0; k + 1 < ts.length; k++) {
          const t0 = ts[k], t1 = ts[k + 1];
          let net = 0;
          for (const [s, e] of L) { if (s < e ? (s <= t0 && e >= t1) : (e <= t0 && s >= t1)) net += s < e ? 1 : -1; }
          if (net > 0) edges.push([mk(c, t0), mk(c, t1)]);
          else if (net < 0) edges.push([mk(c, t1), mk(c, t0)]);
        }
      }
    };
    emit(H, (c, t) => [t, c]);
    emit(V, (c, t) => [c, t]);
    return chainEdges(edges);
  }
  const pkey = p => p[0] + ',' + p[1];
  function chainEdges(edges) {
    const out = new Map();
    edges.forEach((e, i) => { const k = pkey(e[0]); let L = out.get(k); if (!L) out.set(k, L = []); L.push(i); });
    const used = new Uint8Array(edges.length);
    const rings = [];
    for (let i0 = 0; i0 < edges.length; i0++) {
      if (used[i0]) continue;
      const startKey = pkey(edges[i0][0]);
      const ring = [edges[i0][0]];
      let cur = i0; used[cur] = 1;
      for (let guard = 0; guard <= edges.length; guard++) {
        const p = edges[cur][1], k = pkey(p);
        if (k === startKey) break;
        ring.push(p);
        const cand = (out.get(k) || []).filter(j => !used[j]);
        if (!cand.length) break;
        let nx = cand[0];
        if (cand.length > 1) {          // pinch point: keep turning left so regions stay apart
          const a = edges[cur][0], dx = p[0] - a[0], dy = p[1] - a[1];
          let best = -Infinity;
          for (const j of cand) {
            const q = edges[j][1], ex = q[0] - p[0], ey = q[1] - p[1];
            const turn = Math.atan2(dx * ey - dy * ex, dx * ex + dy * ey);
            if (turn > best) { best = turn; nx = j; }
          }
        }
        cur = nx; used[cur] = 1;
      }
      const r = simplifyRing(ring);
      if (r.length >= 3) rings.push(r);
    }
    const outers = [], holes = [];
    for (const r of rings) { const a = ringArea(r); if (a > 1e-9) outers.push(r); else if (a < -1e-9) holes.push(r); }
    return assemble(outers, holes);
  }
  /* drop vertices on a straight run (exactly collinear axis runs, and near-collinear others) */
  function simplifyRing(r) {
    let pts = cleanRing(r, 0);
    let changed = true;
    while (changed && pts.length > 3) {
      changed = false;
      const out = [];
      const n = pts.length;
      for (let i = 0; i < n; i++) {
        const a = pts[(i + n - 1) % n], b = pts[i], c = pts[(i + 1) % n];
        const axisRun = (a[0] === b[0] && b[0] === c[0]) || (a[1] === b[1] && b[1] === c[1]);
        const cr = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
        const len = Math.hypot(c[0] - a[0], c[1] - a[1]);
        const spike = Math.abs(cr) < 1e-9 * Math.max(1, len) && ((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])) < 0;
        if (axisRun || spike || Math.abs(cr) < 1e-12 * Math.max(1, len * len)) { changed = true; continue; }
        out.push(b);
      }
      pts = out;
    }
    return pts;
  }

  /* P cut to the union of axis-aligned rectangles [u0, u1, v0, v1] (in P's frame): the window is
     decomposed into horizontal slabs, P is cut along the slab lines once each, and the slab
     pieces are dissolved back together along those lines. */
  function clipToRects(P, rects) {
    const vs = [...new Set(rects.flatMap(r => [r[2], r[3]]))].sort((a, b) => a - b);
    const b = bbox(P);
    let rest = [P];
    const pieces = [];
    // drop everything below the first line
    for (let i = 0; i < vs.length; i++) {
      const v = vs[i];
      if (v <= b[1]) continue;
      const lo = [], hi = [];
      for (const Q of rest) {
        if (bbox(Q)[3] <= v) { lo.push(Q); continue; }
        const s = splitAxis(Q, 1, v);
        lo.push(...s.lo); hi.push(...s.hi);
      }
      rest = hi;
      if (i > 0) {
        const va = vs[i - 1], vb = v;
        const iv = mergeIntervals(rects.filter(r => r[2] <= va && r[3] >= vb).map(r => [r[0], r[1]]));
        for (const Q of lo) for (const [ua, ub] of iv) {
          let parts = [Q];
          const qb = bbox(Q);
          if (ua > qb[0]) parts = parts.flatMap(X => splitAxis(X, 0, ua).hi);
          if (ub < qb[2]) parts = parts.flatMap(X => splitAxis(X, 0, ub).lo);
          pieces.push(...parts);
        }
      }
      if (!rest.length) break;
    }
    return pieces.length ? dissolve(pieces) : [];
  }
  function mergeIntervals(iv) {
    iv.sort((a, b) => a[0] - b[0]);
    const out = [];
    for (const [a, b] of iv) { const L = out[out.length - 1]; if (L && a <= L[1]) L[1] = Math.max(L[1], b); else out.push([a, b]); }
    return out;
  }

  /* Snap near-coincident vertices onto one bit-identical coordinate; refPoints always win. */
  function snapVertices(polys, refPoints, tol) {
    if (tol <= 0) return polys;
    const cell = tol * 4, tol2 = tol * tol, grid = new Map();
    const gkey = (ix, iy) => ix + ',' + iy;
    const find = p => {
      const kx = Math.floor(p[0] / cell), ky = Math.floor(p[1] / cell);
      let best = null, bd = tol2;
      for (let ix = kx - 1; ix <= kx + 1; ix++) for (let iy = ky - 1; iy <= ky + 1; iy++) {
        const list = grid.get(gkey(ix, iy));
        if (!list) continue;
        for (const q of list) {
          const d = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2;
          if (d <= bd) { bd = d; best = q; }
        }
      }
      return best;
    };
    const register = p => {
      const q = find(p);
      if (q) return q;
      const k = gkey(Math.floor(p[0] / cell), Math.floor(p[1] / cell));
      let list = grid.get(k);
      if (!list) grid.set(k, list = []);
      list.push(p);
      return p;
    };
    for (const p of refPoints) register(p);
    return polys.map(poly => {
      const np = [];
      for (let ri = 0; ri < poly.length; ri++) {
        const nr = cleanRing(poly[ri].map(register), 0);
        if (nr.length < 3 || ringArea(nr) === 0) { if (ri === 0) return poly; continue; }
        np.push(nr);
      }
      return np.length ? np : poly;
    });
  }

  /* total length of boundary that pieces A and B share along cut lines (opposite edges) */
  function sharedLength(A, B) {
    const lines = P => {
      const m = new Map();
      for (const r of P) for (let i = 0, n = r.length; i < n; i++) {
        const a = r[i], b = r[(i + 1) % n];
        let key, s, e;
        if (a[1] === b[1]) { key = 'h' + a[1]; s = a[0]; e = b[0]; } else if (a[0] === b[0]) { key = 'v' + a[0]; s = a[1]; e = b[1]; } else continue;
        let L = m.get(key); if (!L) m.set(key, L = []); L.push([s, e]);
      }
      return m;
    };
    const la = lines(A), lb = lines(B);
    let tot = 0;
    for (const [k, LA] of la) {
      const LB = lb.get(k);
      if (!LB) continue;
      for (const [s1, e1] of LA) for (const [s2, e2] of LB) {
        if ((s1 < e1) === (s2 < e2)) continue;
        const ov = Math.min(Math.max(s1, e1), Math.max(s2, e2)) - Math.max(Math.min(s1, e1), Math.min(s2, e2));
        if (ov > 0) tot += ov;
      }
    }
    return tot;
  }

  // ============================================================================================
  // Segmentation of one zone at one cut angle.
  //   The zone is turned so the cut direction is the u axis. It is cut across v into k strips of
  //   equal width (thin end strips are joined to their neighbour), every strip piece is cut
  //   along u into cells of equal area, and pieces that are too small are absorbed into the
  //   neighbour they share most boundary with (and split again in half when that makes the
  //   neighbour too big). Each piece keeps the rectangles it was cut from, which give its
  //   overlap with the neighbours later on.
  // ============================================================================================
  const COUNT = {
    min: x => Math.max(1, Math.floor(x + 1e-9)),
    target: x => Math.max(1, Math.round(x)),
    max: x => Math.max(1, Math.ceil(x - 1e-9)),
  };
  const smallLimit = o => o.mode === 'min' ? o.T * 0.999 : o.offcut * o.T;
  const bigLimit = o => o.mode === 'max' ? o.T * 1.0005 : o.mode === 'target' ? o.T * 1.5 : Infinity;

  function mkPiece(poly, strip, rects) {
    const bb = bbox(poly);
    return { poly, area: polyArea(poly), bb, rects: rects || [[bb[0], bb[2], bb[1], bb[3]]], strip };
  }
  const bbUnion = (a, b) => [Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.max(a[2], b[2]), Math.max(a[3], b[3])];
  const bbTouch = (a, b, e = 1e-6) => a[0] <= b[2] + e && b[0] <= a[2] + e && a[1] <= b[3] + e && b[1] <= a[3] + e;
  const bbArea = b => (b[2] - b[0]) * (b[3] - b[1]);
  const maxDim = b => Math.max(b[2] - b[0], b[3] - b[1]);

  /* where a strip piece C is cut along u into its cells of equal area: {C, a, cb, cuts, free} */
  function cellPlan(C, o, nCells) {
    const a = polyArea(C), cb = bbox(C), U = cb[2] - cb[0];
    if (nCells === 0 && U <= o.maxLen * 1.0001) return { C, a, cb, cuts: [], offcut: true };
    let n = nCells != null ? Math.max(1, nCells, Math.ceil(U / o.maxLen - 1e-9)) : Math.max(COUNT[o.mode](a / o.T), Math.ceil(U / o.maxLen - 1e-9));
    let cuts = [];
    for (let it = 0; it < 8; it++) {
      cuts = [];
      let loU = cb[0];
      for (let j = 1; j < n; j++) {
        loU = cutAtArea(C, 0, a * j / n, loU, cb[2]);
        cuts.push(loU);
      }
      const bd = [cb[0], ...cuts, cb[2]];
      let long = false;
      for (let j = 0; j < n; j++) if (bd[j + 1] - bd[j] > o.maxLen * 1.0001) long = true;
      if (!long) break;
      n++;
    }
    return { C, a, cb, cuts };
  }
  function cutCells(cp, si, out) {
    let rem = [cp.C];
    for (const t of cp.cuts) {
      const hi = [];
      for (const Q of rem) { const s = splitAxis(Q, 0, t); for (const L of s.lo) out.push(mkPiece(L, si)); hi.push(...s.hi); }
      rem = hi;
    }
    for (const Q of rem) out.push(mkPiece(Q, si));
  }

  /* Line the cuts up across strips. Cells of equal area put the cuts of neighbouring strips at
     different places along their common line, so the corners of the blocks are staggered: where
     a cut from below and a cut from above end close together (T junctions a short way apart),
     each end needs its own GCP and the two crowd each other. Cuts closer than `D` are moved onto
     one line, one pair at a time, closest first, when the cells on both sides stay within the
     size rule and within 25 % of their equal share (the other cuts of the strip piece share out
     the difference). A crossing of two cut lines is one corner for four blocks: one GCP. */
  function alignCuts(strips, bounds, o, D) {
    const TOL = 0.25;
    const cps = [];
    let spanRef = 0;
    strips.forEach((row, si) => row.forEach(cp => {
      if (!cp.cuts.length) return;
      spanRef = Math.max(spanRef, cp.cb[2] - cp.cb[0], cp.cb[3] - cp.cb[1]);
      const ideal = cp.a / (cp.cuts.length + 1);
      let lo = ideal * (1 - TOL), hi = ideal * (1 + TOL);
      if (o.mode === 'min') lo = Math.max(lo, Math.min(o.T * 0.999, ideal * 0.999));
      if (o.mode === 'max') hi = Math.min(hi, Math.max(o.T * 1.0005, ideal * 1.001));
      cp.si = si; cp.lim = [lo, hi]; cp.ideal = ideal; cp.pin = cp.cuts.map(() => null);
      cps.push(cp);
    }));
    if (!cps.length) return 0;
    const minW = Math.max(1e-6, spanRef * 1e-4), e = minW;
    const cuts = [];                              // every cut: {cp, k}; cluster: cuts on one line
    const byStrip = new Map();
    for (const cp of cps) cp.cuts.forEach((_, k) => {
      const c = { cp, k, id: cuts.length };
      cuts.push(c);
      let L = byStrip.get(cp.si);
      if (!L) byStrip.set(cp.si, L = []);
      L.push(c);
    });
    const cl = cuts.map((c, i) => [i]);
    const of = cuts.map((c, i) => i);
    const u = c => c.cp.cuts[c.k];
    // the cuts of a strip piece with some of them held: the others share out the area between
    const layoutOf = (cp, pin) => {
      const n = cp.cuts.length, out = cp.cuts.slice();
      let k0 = -1, uL = cp.cb[0], aL = 0;
      for (let k = 0; k <= n; k++) {
        if (k < n && pin[k] == null) continue;
        const uR = k < n ? pin[k] : cp.cb[2], aR = k < n ? areaBelow(cp.C, 0, uR) : cp.a;
        if (uR <= uL + minW) return null;
        let loU = uL;
        for (let j = k0 + 1; j < k; j++) {
          loU = cutAtArea(cp.C, 0, aL + (aR - aL) * (j - k0) / (k - k0), loU, uR);
          out[j] = loU;
        }
        if (k < n) out[k] = uR;
        k0 = k; uL = uR; aL = aR;
      }
      return out;
    };
    const badness = (cp, cs) => {
      const bd = [cp.cb[0], ...cs, cp.cb[2]];
      let prev = 0, worst = 0;
      for (let j = 0; j + 1 < bd.length; j++) {
        if (bd[j + 1] - bd[j] <= minW || bd[j + 1] - bd[j] > o.maxLen * 1.0001) return Infinity;
        const cum = j + 1 < bd.length - 1 ? areaBelow(cp.C, 0, bd[j + 1]) : cp.a, x = cum - prev;
        prev = cum;
        if (x < cp.lim[0] || x > cp.lim[1]) return Infinity;
        worst = Math.max(worst, Math.abs(x - cp.ideal) / cp.ideal);
      }
      return worst;
    };
    // close ends of cuts from neighbouring strips on their common line
    const ends = (a, b, vB) => {
      const ua = u(a), ub = u(b);
      if (Math.abs(ua - ub) >= D) return false;
      const lo = a.cp.C, hi = b.cp.C;
      for (const x of [ua, ub, (ua + ub) / 2]) if (!inPoly([x, vB - e], lo) || !inPoly([x, vB + e], hi)) return false;
      return true;
    };
    const blocked = new Set();
    let joined = 0;
    for (let guard = 0; guard < 400; guard++) {
      let best = null;
      for (const [si, listA] of byStrip) {
        const listB = byStrip.get(si + 1);
        if (!listB) continue;
        const vB = bounds[si + 1];
        for (const a of listA) for (const b of listB) {
          if (of[a.id] === of[b.id] || blocked.has(a.id + ':' + b.id)) continue;
          const d = Math.abs(u(a) - u(b));
          if (d >= D || (best && d >= best.d)) continue;
          if (ends(a, b, vB)) best = { a, b, d };
        }
      }
      if (!best) break;
      const { a, b } = best;
      const X = cl[of[a.id]], Y = cl[of[b.id]];
      const strips2 = new Set(X.map(i => cuts[i].cp.si));
      if (Y.some(i => strips2.has(cuts[i].cp.si))) { blocked.add(a.id + ':' + b.id); continue; }
      const M = X.concat(Y), touched = [...new Set(M.map(i => cuts[i].cp))];
      let pick = null;
      for (const at of [(u(a) + u(b)) / 2, u(a), u(b)]) {
        const res = [];
        let worst = 0;
        for (const cp of touched) {
          const pin = cp.pin.slice();
          for (const i of M) if (cuts[i].cp === cp) pin[cuts[i].k] = at;
          const cs = layoutOf(cp, pin);
          const w = cs ? badness(cp, cs) : Infinity;
          if (!isFinite(w)) { worst = Infinity; break; }
          worst = Math.max(worst, w);
          res.push({ cp, pin, cs });
        }
        if (isFinite(worst) && (!pick || worst < pick.worst - 1e-9)) pick = { worst, res };
      }
      if (!pick) { blocked.add(a.id + ':' + b.id); continue; }
      for (const r of pick.res) { r.cp.pin = r.pin; r.cp.cuts = r.cs; }
      const keep = of[a.id], drop = of[b.id];
      for (const i of cl[drop]) of[i] = keep;
      cl[keep] = M; cl[drop] = [];
      joined++;
    }
    return joined;
  }

  function halve(p, o) {               // split a piece in two of equal area, the better-shaped way
    let best = null;
    for (const axis of [0, 1]) {
      const t = cutAtArea(p.poly, axis, p.area / 2, p.bb[axis], p.bb[axis + 2]);
      const s = splitAxis(p.poly, axis, t);
      if (s.lo.length !== 1 || s.hi.length !== 1) continue;
      const clip = (lo) => p.rects.map(r => axis === 0 ? (lo ? [r[0], Math.min(r[1], s.c), r[2], r[3]] : [Math.max(r[0], s.c), r[1], r[2], r[3]])
        : (lo ? [r[0], r[1], r[2], Math.min(r[3], s.c)] : [r[0], r[1], Math.max(r[2], s.c), r[3]])).filter(r => r[0] < r[1] && r[2] < r[3]);
      const A = mkPiece(s.lo[0], p.strip, clip(true)), B = mkPiece(s.hi[0], p.strip, clip(false));
      if (maxDim(A.bb) > o.maxLen * 1.0001 || maxDim(B.bb) > o.maxLen * 1.0001) continue;
      const waste = bbArea(A.bb) - A.area + bbArea(B.bb) - B.area;
      if (!best || waste < best.waste) best = { waste, pieces: [A, B] };
    }
    return best && best.pieces;
  }

  /* Relative tolerance for ties: V8 and CPython differ in the last bits of sin/cos/atan2, so exact
     ties (twin offcuts) must resolve by order, not by float noise, to keep both engines in step. */
  const TIE = 1e-9;
  function absorb(pieces, o) {
    const lim = smallLimit(o), big = bigLimit(o);
    const skip = new Set();
    for (let guard = 0; guard < 400; guard++) {
      let target = -1;
      for (let i = 0; i < pieces.length; i++) {
        const p = pieces[i];
        if (p.area < lim && !skip.has(p) && (target < 0 || p.area < pieces[target].area - TIE * Math.max(1, pieces[target].area))) target = i;
      }
      if (target < 0) break;
      const p = pieces[target];
      let best = -1, bestScore = -Infinity;
      for (let j = 0; j < pieces.length; j++) {
        if (j === target) continue;
        const q = pieces[j];
        if (!bbTouch(p.bb, q.bb)) continue;
        const sh = sharedLength(p.poly, q.poly);
        if (sh <= 1e-9) continue;
        const mb = bbUnion(p.bb, q.bb), ma = p.area + q.area;
        if (maxDim(mb) > o.maxLen * 1.0001 && !(o.mode !== 'min' && ma > big)) continue;
        let sc = sh / Math.sqrt(p.area + 1e-9) - (bbArea(mb) - ma) / Math.max(ma, 1e-12) - 0.4 * ma / o.T;
        if (o.mode === 'max' && ma > big) sc -= 0.5;
        if (sc > bestScore + TIE) { bestScore = sc; best = j; }
      }
      if (best < 0) { skip.add(p); continue; }
      const q = pieces[best];
      const merged = dissolve([p.poly, q.poly]);
      if (merged.length !== 1) { skip.add(p); continue; }
      let np = mkPiece(merged[0], q.strip, p.rects.concat(q.rects));
      let repl = [np];
      if ((np.area > big && o.mode !== 'min') || (o.mode === 'min' && np.area >= 2 * o.T) || maxDim(np.bb) > o.maxLen * 1.0001) {
        const h = halve(np, o);
        if (h && h[0].area >= lim * 0.999 && h[1].area >= lim * 0.999) repl = h;
        else if (maxDim(np.bb) > o.maxLen * 1.0001) { skip.add(p); continue; }
      }
      pieces = pieces.filter((_, i) => i !== target && i !== best).concat(repl);
    }
    return pieces;
  }

  /* A piece's length as it is reported and checked: the long side of its smallest bounding
     rectangle (QGIS's oriented minimum bounding box), which can be longer than its extent along
     the strip when the cuts are not square to its sides. */
  function pieceLen(p) {
    if (p.len == null) { const m = minRect(p.poly); p.len = Math.max(m.w, m.h); }
    return p.len;
  }
  /* split pieces that are longer than maxLen in two of equal area, along the zone's own axes
     (so the overlap stays exact), the way that leaves the shorter halves; the 2 km rule wins over
     the minimum size */
  function splitLong(pieces, o) {
    const out = [], queue = pieces.slice();
    for (let guard = 0; queue.length && guard < 200; guard++) {
      const p = queue.shift();
      if (pieceLen(p) <= o.maxLen * 1.0005) { out.push(p); continue; }
      let best = null;
      for (const axis of [0, 1]) {
        const t = cutAtArea(p.poly, axis, p.area / 2, p.bb[axis], p.bb[axis + 2]);
        const s = splitAxis(p.poly, axis, t);
        if (s.lo.length !== 1 || s.hi.length !== 1) continue;
        const clip = lo => p.rects.map(r => axis === 0 ? (lo ? [r[0], Math.min(r[1], s.c), r[2], r[3]] : [Math.max(r[0], s.c), r[1], r[2], r[3]])
          : (lo ? [r[0], r[1], r[2], Math.min(r[3], s.c)] : [r[0], r[1], Math.max(r[2], s.c), r[3]])).filter(r => r[0] < r[1] && r[2] < r[3]);
        const A = mkPiece(s.lo[0], p.strip, clip(true)), B = mkPiece(s.hi[0], p.strip, clip(false));
        const L = Math.max(pieceLen(A), pieceLen(B));
        if (!best || L < best.L) best = { L, pieces: [A, B] };
      }
      if (!best) { out.push(p); continue; }
      queue.push(...best.pieces);
    }
    return out.concat(queue);
  }

  /* cost in "flights": one per segment, plus flying outside the area (bounding box in the cut
     frame minus the area), plus penalties for breaking the size rules */
  function costOf(pieces, o) {
    let c = 0;
    const lim = smallLimit(o), big = bigLimit(o);
    const A = pieces.reduce((s, p) => s + p.area, 0);
    const N = COUNT[o.mode](A / o.T), ideal = A / N;
    for (const p of pieces) {
      const w = p.bb[2] - p.bb[0], h = p.bb[3] - p.bb[1], aspect = Math.max(w, h) / Math.max(1e-9, Math.min(w, h));
      c += 1 + 0.5 * (bbArea(p.bb) - p.area) / o.T + 0.6 * Math.abs(p.area - ideal) / ideal + 0.08 * Math.max(0, aspect - 2.5);
      if (Math.max(maxDim(p.bb), pieceLen(p)) > o.maxLen * 1.0005) c += 3;
      if (p.area < lim) c += o.mode === 'min' ? 0.6 : 0.4;
      if (p.area > big) c += o.mode === 'max' ? 2 : 0.4;
      if (p.area < 0.25 * o.T) c += 0.3;
    }
    return c + 1.5 * Math.abs(pieces.length - N);
  }

  /* integers n_i (sum N, each >= floor) shared out in proportion to weights, largest remainder */
  function shareOut(weights, N, floor) {
    if (!weights.length) return [];
    const W = weights.reduce((s, w) => s + w, 0) || 1;
    const x = weights.map(w => w * N / W);
    const n = x.map(v => Math.max(floor, Math.floor(v)));
    let tot = n.reduce((s, v) => s + v, 0);
    while (tot > N) {
      let i = -1;
      n.forEach((v, j) => { if (v > floor && (i < 0 || x[j] - v < x[i] - n[i])) i = j; });
      if (i < 0) break;
      n[i]--; tot--;
    }
    while (tot < N) {
      let i = 0;
      n.forEach((v, j) => { if (x[j] - v > x[i] - n[i]) i = j; });
      n[i]++; tot++;
    }
    return n;
  }

  /* Give each strip component a whole number of exact-area cells; hand surplus slabs upward into
     the touching component of `rest` via exact dissolve so the next strip absorbs them cleanly. */
  function balanceStrip(comps, rest, unit) {
    rest = rest.slice();
    const outComps = [], counts = [];
    for (const comp of comps) {
      const a = polyArea(comp);
      const nc = Math.floor(a / unit + 1e-9);
      const surplus = a - nc * unit;
      if (surplus <= unit * 1e-9) { outComps.push(comp); counts.push(Math.max(nc, 0)); continue; }
      let lower = [], slabs = [comp];
      if (nc > 0) {
        const cb = bbox(comp);
        const t = cutAtArea(comp, 1, nc * unit, cb[1], cb[3]);
        const sp = splitAxis(comp, 1, t);
        lower = sp.lo; slabs = sp.hi;
      }
      let ok = (nc === 0 || lower.length === 1) && slabs.length > 0 && rest.length > 0;
      const newRest = rest.slice();
      if (ok) {
        for (const s of slabs) {
          const sb = bbox(s);
          let bestJ = -1, bestSh = 0;
          for (let j = 0; j < newRest.length; j++) {
            const rb = bbox(newRest[j]);
            if (rb[1] > sb[3] + 1e-9 || rb[0] > sb[2] || rb[2] < sb[0]) continue;
            const sh = sharedLength(s, newRest[j]);
            if (sh > bestSh) { bestSh = sh; bestJ = j; }
          }
          if (bestJ < 0) { ok = false; break; }
          const merged = dissolve([newRest[bestJ], s]);
          if (merged.length !== 1) { ok = false; break; }
          newRest[bestJ] = merged[0];
        }
      }
      if (ok) {
        rest = newRest;
        if (nc > 0) { outComps.push(lower[0]); counts.push(nc); }
      } else {
        outComps.push(comp);
        counts.push(Math.round(a / unit));
      }
    }
    return { comps: outComps, rest, counts };
  }

  /* k strips placed by area so that strip i holds exactly m_i cells' worth (A/N each); each
     strip piece is then cut into its cells of equal area, with surplus slab balancing across
     multi-component strips. */
  function segmentZone(Z, ang, k, o, align = false) {
    const R = rotatePoly(Z, ang);
    const A = polyArea(R), b = bbox(R), V = b[3] - b[1];
    const N = o.forcedN != null ? o.forcedN : COUNT[o.mode](A / o.T);
    k = Math.max(1, Math.min(k, N));
    const nat = [];
    let prev = 0;
    for (let i = 1; i <= k; i++) { const cum = i === k ? A : areaBelow(R, 1, b[1] + V * i / k); nat.push(Math.max(0, cum - prev)); prev = cum; }
    const m = shareOut(nat, N, 1);
    const unit = A / Math.max(1, N), bounds = [b[1]];
    let cum = 0, loV = b[1];
    for (let i = 0; i < k - 1; i++) { cum += m[i] * unit; loV = cutAtArea(R, 1, cum, loV, b[3]); bounds.push(loV); }
    bounds.push(b[3]);
    const strips = [];
    let rest = [R], used = 0, balancedPrev = false, multiComp = false;
    for (let i = 0; i < k; i++) {
      let comps;
      if (i < k - 1) {
        const lo = [], hi = [];
        for (const Q of rest) { const s = splitAxis(Q, 1, bounds[i + 1]); lo.push(...s.lo); hi.push(...s.hi); }
        comps = lo; rest = hi;
      } else { comps = rest; rest = []; }
      if (!comps.length) { strips.push([]); continue; }
      if (comps.length > 1) multiComp = true;
      let counts;
      if (rest.length) {
        if (comps.length === 1 && !balancedPrev) counts = [m[i]];
        else {
          const bal = balanceStrip(comps, rest, unit);
          comps = bal.comps; rest = bal.rest; counts = bal.counts;
          balancedPrev = true;
        }
      } else {
        const rem = Math.max(0, N - used);
        counts = comps.length === 1 ? [rem] : shareOut(comps.map(polyArea), rem, 0);
      }
      used += counts.reduce((s, v) => s + v, 0);
      strips.push(comps.map((C, j) => cellPlan(C, o, counts[j] || 0)));
    }
    const aligned = align && k > 1 ? alignCuts(strips, bounds, o, ALIGN * Math.sqrt(Math.max(unit, 1e-12))) : 0;
    const pieces = [];
    strips.forEach((row, i) => row.forEach(cp => cutCells(cp, i, pieces)));
    const final = splitLong(absorb(pieces, o), o);
    const err = unit > 0 ? final.reduce((mx, p) => Math.max(mx, Math.abs(p.area - unit) / unit), 0) : 0;
    return { ang, k, R, pieces: final, cost: costOf(final, o), aligned, err, countOk: final.length === N, multiComp };
  }
  const ALIGN = 0.3;      // cut ends closer than this x the side of a block are lined up

  function stripCounts(Z, ang, o) {
    const [, V] = extentAt(Z, ang);
    const A = polyArea(Z), N = o.forcedN != null ? o.forcedN : COUNT[o.mode](A / o.T);
    const kmin = Math.max(1, Math.ceil(V / o.maxLen - 1e-9));
    const kmax = Math.max(N, kmin);
    const k0 = Math.min(kmax, Math.max(kmin, Math.round(V / Math.sqrt(Math.max(1e-12, A) / Math.max(1, N)))));
    return [...new Set([k0 - 1, k0, k0 + 1].filter(k => k >= kmin && k <= kmax))].sort((a, b) => a - b);
  }

  /* The cut angle and strip count with the lowest cost for zone Z (part frame). o.angle (radians)
     fixes the angle. Returns the segmentZone result. */
  function bestSegmentation(Z, o) {
    const A = polyArea(Z), mr = minRect(Z);
    const longAng = mr.w >= mr.h ? mr.ang : (mr.ang + Math.PI / 2) % Math.PI;
    const N = o.forcedN != null ? o.forcedN : COUNT[o.mode](A / o.T);
    const fits = Math.max(mr.w, mr.h) <= o.maxLen * 1.0001;
    if (o.angle == null && fits && A <= Math.min(bigLimit(o), o.mode === 'min' ? 2 * o.T : Infinity) && N <= 1) {
      const R = rotatePoly(Z, longAng);
      const pieces = [mkPiece(R, 0)];
      return { ang: longAng, k: 1, R, pieces, cost: costOf(pieces, o), single: true };
    }
    let best = null;
    const tryAng = ang => {
      ang = ((ang % Math.PI) + Math.PI) % Math.PI;
      for (const k of stripCounts(Z, ang, o)) {
        let r = segmentZone(Z, ang, k, o);
        if (k > 1 && r.multiComp && (r.err > 1e-3 || !r.countOk)) {
          const flipped = segmentZone(Z, ang + Math.PI, k, o);
          if (flipped.cost < r.cost - 1e-9) r = flipped;
        }
        if (!best || r.cost < best.cost - 1e-9) best = r;
      }
    };
    // the cuts lined up across strips; the cost (which decides zones) stays that of the plain layout
    const lineUp = r => { if (!o.align || r.k < 2) return r; const a = segmentZone(Z, r.ang, r.k, o, true); return a.aligned ? { ...a, cost: r.cost } : r; };
    if (o.angle != null) { tryAng(o.angle); return lineUp(best); }
    const cand = new Set();
    let step = o.coarse ? 10 : 6;
    if (N > 400) step = Math.max(step, 15);
    else if (N > 120) step = Math.max(step, 10);
    for (let d = 0; d < 180; d += step) cand.add(d);
    cand.add(Math.round(((mr.ang * R2D) % 180 + 180) % 180 * 10) / 10);
    cand.add(Math.round(((mr.ang * R2D + 90) % 180 + 180) % 180 * 10) / 10);
    for (const d of [...cand].sort((a, b) => a - b)) tryAng(d * D2R);
    if (!o.coarse) {
      const b0 = best.ang;
      const refine = N <= 120 ? [-3, -2, -1, 1, 2, 3] : [-2, 2];
      for (const dd of refine) tryAng(b0 + dd * D2R);
    }
    return lineUp(best);
  }

  // ============================================================================================
  // Orientation zones. A bent area (an L, a dog-leg corridor) has no single good cut angle. It is
  // split by a chord from a reflex corner (along one of the corner's edges or across the bend),
  // shifted parallel when possible so each zone holds an exact integer multiple of the ideal block
  // area, into zones that each get their own angle, when that lowers the cost by a clear margin.
  // ============================================================================================
  function chordSplitAt(P, phi, vCut, targetU, uTol, minChordLen) {
    const c = Math.cos(phi), s = Math.sin(phi);
    const R = rotatePoly(P, phi);
    const sp = splitAxis(R, 1, vCut);
    if (!sp.lo.length || !sp.hi.length) return null;
    const cv = sp.c;
    const xs = [];
    for (const ring of R) for (let i = 0, n = ring.length, j = n - 1; i < n; j = i++) {
      const a = ring[j], b = ring[i];
      if ((a[1] > cv) !== (b[1] > cv)) xs.push(a[0] + (cv - a[1]) * (b[0] - a[0]) / (b[1] - a[1]));
    }
    xs.sort((p, q) => p - q);
    let chord = null, bestDist = Infinity;
    for (let k = 0; k + 1 < xs.length; k += 2) {
      const xa = xs[k], xb = xs[k + 1];
      if (xb - xa <= minChordLen) continue;
      if (uTol >= 0) {
        if (Math.abs(xa - targetU) < uTol) { chord = [xa, xb]; break; }
      } else {
        const d = xa <= targetU && targetU <= xb ? 0 : Math.min(Math.abs(xa - targetU), Math.abs(xb - targetU));
        if (d < bestDist) { bestDist = d; chord = [xa, xb]; }
      }
    }
    if (!chord) return null;
    const pieces = [...sp.lo.map(p => ({ p, lo: true })), ...sp.hi.map(p => ({ p, lo: false }))];
    const edgesOn = P2 => {
      const L = [];
      for (const ring of P2) for (let i = 0, n = ring.length; i < n; i++) { const a = ring[i], b = ring[(i + 1) % n]; if (a[1] === cv && b[1] === cv) L.push([Math.min(a[0], b[0]), Math.max(a[0], b[0])]); }
      return L;
    };
    const ed = pieces.map(x => edgesOn(x.p));
    const parent = pieces.map((_, i) => i);
    const find = i => parent[i] === i ? i : (parent[i] = find(parent[i]));
    for (let i = 0; i < pieces.length; i++) for (let j = 0; j < pieces.length; j++) {
      if (!pieces[i].lo || pieces[j].lo) continue;
      for (const [a0, a1] of ed[i]) for (const [b0, b1] of ed[j]) {
        const lo = Math.max(a0, b0), hi = Math.min(a1, b1);
        if (hi - lo <= 1e-9) continue;
        const mid = (lo + hi) / 2;
        if (!(mid > chord[0] && mid < chord[1])) parent[find(i)] = find(j);
      }
    }
    const groups = new Map();
    pieces.forEach((x, i) => { const g = find(i); if (!groups.has(g)) groups.set(g, { polys: [], lo: x.lo }); groups.get(g).polys.push(x.p); });
    if (groups.size !== 2) return null;
    const zones = [];
    for (const g of groups.values()) {
      const d = g.polys.length > 1 ? dissolve(g.polys) : g.polys;
      if (d.length !== 1) return null;
      zones.push({ poly: unrotatePoly(d[0], phi), lo: g.lo });
    }
    const a = unrotatePt([chord[0], cv], phi), b = unrotatePt([chord[1], cv], phi);
    const nrm = [-s, c];                 // +v of the chord frame, in the part frame
    const res = zones.map(z => ({ poly: z.poly, lo: z.lo, chord: { a, b, n: z.lo ? nrm : [-nrm[0], -nrm[1]] } }));
    res.sort((x, y) => (x.lo ? 0 : 1) - (y.lo ? 0 : 1));
    return { zones: res, chord };
  }
  function chordSplit(P, r, phi) {
    const c = Math.cos(phi), s = Math.sin(phi);
    const ru = r[0] * c + r[1] * s, rv = -r[0] * s + r[1] * c;
    const span = polySpan(P);
    const res = chordSplitAt(P, phi, rv, ru, Math.max(1e-4, span * 5e-5), Math.max(1e-4, span * 1e-4));
    return res ? res.zones : null;
  }
  function shiftChordToExactArea(P, phi, rv0, chord0, targetLoArea, unitArea) {
    const span = polySpan(P), minChord = Math.max(1e-4, span * 1e-4);
    const chordMidU = 0.5 * (chord0[0] + chord0[1]);
    const evalAt = vTry => {
      const res = chordSplitAt(P, phi, vTry, chordMidU, -1, minChord);
      return res ? { a: polyArea(res.zones[0].poly), z: res.zones } : null;
    };
    const base = evalAt(rv0);
    if (!base) return null;
    if (Math.abs(base.a - targetLoArea) <= unitArea * 1e-5) return base.z;
    const dir = targetLoArea > base.a ? 1 : -1, step = 0.04 * span;
    let vPrev = rv0, aPrev = base.a, zPrev = base.z, bracket = null;
    for (let k = 1; k < 16; k++) {
      let vTry = rv0 + dir * step * k;
      let ev = evalAt(vTry);
      if (!ev) {
        vTry = 0.5 * (vPrev + vTry);
        ev = evalAt(vTry);
        if (!ev) return null;
      }
      if ((dir > 0 && ev.a >= targetLoArea) || (dir < 0 && ev.a <= targetLoArea)) {
        bracket = [vPrev, vTry, aPrev, ev.a, zPrev, ev.z];
        break;
      }
      vPrev = vTry; aPrev = ev.a; zPrev = ev.z;
    }
    if (!bracket) return null;
    let [vA, vB, aA, aB, zA, bestZ] = bracket;
    let bestErr = Math.abs(aB - targetLoArea);
    if (Math.abs(aA - targetLoArea) < bestErr) { bestErr = Math.abs(aA - targetLoArea); bestZ = zA; }
    const vTol = Math.max(1e-10, span * 1e-11);
    for (let it = 0; it < 32; it++) {
      if (Math.abs(vB - vA) <= vTol) break;
      const vM = 0.5 * (vA + vB), ev = evalAt(vM);
      if (!ev) break;
      const err = Math.abs(ev.a - targetLoArea);
      if (err < bestErr) { bestErr = err; bestZ = ev.z; }
      if (err <= unitArea * 1e-6) return ev.z;
      if ((ev.a < targetLoArea) === (aA < aB)) { vA = vM; aA = ev.a; } else { vB = vM; aB = ev.a; }
    }
    return bestErr <= unitArea * 1e-4 ? bestZ : null;
  }

  function reflexCorners(P, minTurn) {
    const r = P[0], n = r.length, out = [];
    for (let i = 0; i < n; i++) {
      const a = r[(i + n - 1) % n], b = r[i], c = r[(i + 1) % n];
      const d1 = [b[0] - a[0], b[1] - a[1]], d2 = [c[0] - b[0], c[1] - b[1]];
      const turn = Math.atan2(d1[0] * d2[1] - d1[1] * d2[0], d1[0] * d2[0] + d1[1] * d2[1]);
      if (turn < -minTurn) out.push({ i, p: b, d1, d2, turn });
    }
    return out;
  }

  const mrWaste = P => { const m = minRect(P); return m.area - polyArea(P); };

  /* zones of part P: [{poly, chords: [{a, b, n}], forcedN}] */
  function zonesOf(P, o, depth = 0, chords = []) {
    const A = polyArea(P);
    const N = o.forcedN != null ? o.forcedN : COUNT[o.mode](A / o.T);
    const one = [{ poly: P, chords, forcedN: o.forcedN != null ? o.forcedN : null }];
    if (o.angle != null || !o.zones || depth >= 3 || N < 3 || A < 2.5 * o.T) return one;
    const w0 = mrWaste(P);
    if (w0 < 0.08 * A) return one;
    const base = bestSegmentation(P, { ...o, coarse: true, forcedN: N }).cost;
    const unitArea = A / N, span = polySpan(P);
    const cands = [];
    for (const rc of reflexCorners(P, 12 * D2R)) {
      const l1 = Math.hypot(rc.d1[0], rc.d1[1]) || 1, l2 = Math.hypot(rc.d2[0], rc.d2[1]) || 1;
      const dirs = [Math.atan2(rc.d1[1], rc.d1[0]), Math.atan2(-rc.d2[1], -rc.d2[0]),
        Math.atan2(rc.d1[1] / l1 - rc.d2[1] / l2, rc.d1[0] / l1 - rc.d2[0] / l2)];
      for (const phi of dirs) {
        const c = Math.cos(phi), s = Math.sin(phi);
        const ru = rc.p[0] * c + rc.p[1] * s, rv0 = -rc.p[0] * s + rc.p[1] * c;
        const cs = chordSplitAt(P, phi, rv0, ru, Math.max(1e-4, span * 5e-5), Math.max(1e-4, span * 1e-4));
        if (!cs) continue;
        const a0 = polyArea(cs.zones[0].poly), a1 = polyArea(cs.zones[1].poly);
        if (Math.min(a0, a1) < Math.max(1.2 * o.T, 0.08 * A)) continue;
        const gain = w0 - mrWaste(cs.zones[0].poly) - mrWaste(cs.zones[1].poly);
        if (gain > 0.05 * A) cands.push({ z: cs.zones, chord: cs.chord, phi, rv0, a0, gain });
      }
    }
    cands.sort((p, q) => q.gain - p.gain);
    let best = null;
    for (const c of cands.slice(0, 4)) {
      const evalSplit = (zs, ns, exact) => {
        const cost = zs.reduce((s, z, idx) => s + bestSegmentation(z.poly, { ...o, coarse: true, forcedN: ns[idx] }).cost, 0);
        if (!best || cost < best.cost - 1e-9) best = { z: zs, ns, exact, cost };
      };
      evalSplit(c.z, [null, null], false);
      const n0 = Math.max(1, Math.min(N - 1, Math.round(c.a0 / unitArea))), n1 = N - n0;
      const shifted = shiftChordToExactArea(P, c.phi, c.rv0, c.chord, n0 * unitArea, unitArea);
      if (shifted) {
        const sa0 = polyArea(shifted[0].poly), sa1 = polyArea(shifted[1].poly);
        if (Math.min(sa0, sa1) >= Math.max(0.85 * unitArea, 0.05 * A)) evalSplit(shifted, [n0, n1], true);
      }
    }
    const margin = best && best.exact ? Math.min(0.5, 0.2 + 0.015 * N) : (0.3 + 0.03 * N);
    if (!best || best.cost > base - margin) return one;
    const out = [];
    best.z.forEach((z, idx) => {
      const keep = chords.filter(ch => touchesLine(z.poly, ch));
      out.push(...zonesOf(z.poly, { ...o, forcedN: best.ns[idx] }, depth + 1, keep.concat([z.chord])));
    });
    return out;
  }
  function touchesLine(P, ch) {
    const dx = ch.b[0] - ch.a[0], dy = ch.b[1] - ch.a[1], L = Math.hypot(dx, dy);
    if (L <= 1e-12) return false;
    const tol = Math.max(1e-4, L * 1e-5);
    let on = 0;
    for (const p of P[0]) {
      const d = Math.abs((p[0] - ch.a[0]) * dy - (p[1] - ch.a[1]) * dx) / L;
      const t = ((p[0] - ch.a[0]) * dx + (p[1] - ch.a[1]) * dy) / (L * L);
      if (d < tol && t > -1e-3 && t < 1 + 1e-3) on++;
    }
    return on >= 2;
  }

  /* Move the edges of polygon F that lie on a zone chord outward by d (the overlap into the
     neighbouring zone). At each end of the chord run, the edge that meets it is followed on to
     the moved line: along the area's own boundary when it is an edge of the area (so the
     overlap never leaves the area), otherwise along its own line (a cut line of the zone). */
  function pushChords(F, chords, d, P) {
    if (!chords.length || d <= 0) return F;
    const onP = x => P && boundaryDist(x, P) < 1e-3;
    return F.map(ring => {
      let r = ring;
      for (const ch of chords) {
        const dx = ch.b[0] - ch.a[0], dy = ch.b[1] - ch.a[1], L = Math.hypot(dx, dy);
        if (L < 1e-9) continue;
        const sd = x => (x[0] - ch.a[0]) * ch.n[0] + (x[1] - ch.a[1]) * ch.n[1];   // distance past the chord
        const onLine = p => {
          const t = ((p[0] - ch.a[0]) * dx + (p[1] - ch.a[1]) * dy) / (L * L);
          return Math.abs(sd(p)) < 1e-3 && t > -1e-3 && t < 1 + 1e-3;
        };
        const n = r.length, on = r.map(onLine);
        if (on.filter(Boolean).length < 2) continue;
        // follow the area boundary from p (arriving from `from`) until it is d past the chord
        const walk = (p, from) => {
          for (const R of P || []) for (let j = 0, m = R.length; j < m; j++) {
            const a = R[j], b = R[(j + 1) % m];
            const L2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2;
            if (!L2) continue;
            const t = ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / L2;
            if (t < -1e-9 || t > 1 + 1e-9) continue;
            const px = a[0] + t * (b[0] - a[0]) - p[0], py = a[1] + t * (b[1] - a[1]) - p[1];
            if (px * px + py * py > 1e-6) continue;
            const fwd = (p[0] - from[0]) * (b[0] - a[0]) + (p[1] - from[1]) * (b[1] - a[1]) > 0;
            const path = [];
            let cur = p, k = fwd ? (j + 1) % m : j;
            for (let step = 0; step < m + 1; step++) {
              const nx = R[k], s0 = sd(cur), s1 = sd(nx);
              if (s1 >= d && Math.abs(s1 - s0) > 1e-12) {
                const f = (d - s0) / (s1 - s0);
                path.push([cur[0] + f * (nx[0] - cur[0]), cur[1] + f * (nx[1] - cur[1])]);
                return path;
              }
              if (s1 < -1e-6 && step > 0) return null;        // turned back into the zone
              path.push(nx);
              cur = nx;
              k = fwd ? (k + 1) % m : (k + m - 1) % m;
            }
            return null;
          }
          return null;
        };
        const extend = (p, from) => {     // along the line from -> p
          const ex = p[0] - from[0], ey = p[1] - from[1], den = ex * ch.n[0] + ey * ch.n[1], el = Math.hypot(ex, ey);
          if (Math.abs(den) > 0.2 * el) {
            const t = d / den, x = [p[0] + t * ex, p[1] + t * ey];
            if (t > 0 && Math.hypot(x[0] - p[0], x[1] - p[1]) < 6 * d) return [x];
          }
          return null;
        };
        const out = [];
        for (let i = 0; i < n; i++) {
          const p = r[i];
          if (!on[i]) { out.push(p); continue; }
          const prevOn = on[(i + n - 1) % n], nextOn = on[(i + 1) % n];
          if (!prevOn && !nextOn) { out.push(p); continue; }
          const q = [p[0] + ch.n[0] * d, p[1] + ch.n[1] * d];
          if (prevOn && nextOn) { out.push(q); continue; }
          const other = !prevOn ? r[(i + n - 1) % n] : r[(i + 1) % n];
          const viaArea = onP(p) && onP(other) && onP([(p[0] + other[0]) / 2, (p[1] + other[1]) / 2]);
          const path = (viaArea ? walk(p, other) : null) || extend(p, other) || [q];
          if (!prevOn) out.push(p, ...path);
          else out.push(...path.slice().reverse(), p);
        }
        r = cleanRing(out, 1e-9);
      }
      return r;
    });
  }

  // ============================================================================================
  // One part: zones, segments (core = the area's own share, fly = with the overlap: what the
  // drone flies and what is written for DJI Pilot 2), in the part frame.
  // ============================================================================================
  function flyPolygon(R, piece, half) {
    if (half <= 0) return [piece.poly];
    const rects = piece.rects.map(r => [r[0] - half, r[1] + half, r[2] - half, r[3] + half]);
    const all = clipToRects(R, rects);
    const t = interiorPoint(piece.poly);
    const keep = all.filter(Q => inPoly(t, Q));
    return keep.length ? keep : [piece.poly];
  }

  function planPart(P, o) {
    const zones = zonesOf(P, o);
    const segs = [];
    const half = o.overlap / 2;
    zones.forEach((z, zi) => {
      const zo = z.forcedN != null ? { ...o, forcedN: z.forcedN } : o;
      const r = bestSegmentation(z.poly, zo);
      z.ang = r.ang;
      z.k = r.k;
      const ordered = orderPieces(r.pieces);
      for (const p of ordered) {
        const core = unrotatePoly(p.poly, r.ang);
        let fly;
        if (half <= 0) fly = core;
        else {
          fly = flyPolygon(r.R, p, half).map(Q => unrotatePoly(Q, r.ang))[0];
          fly = pushChords(fly, z.chords, half, P);
        }
        segs.push({ zone: zi, ang: r.ang, core, fly, area: p.area, flyArea: polyArea(fly), bbZone: p.bb, strip: p.strip });
      }
    });
    if (segs.length) {
      const refPts = P.flat();
      const tol = Math.max(polySpan(P) * 1e-9, 1e-9);
      const snappedCores = snapVertices(segs.map(s => s.core), refPts, tol);
      const snappedFlys = half > 0 ? snapVertices(segs.map(s => s.fly), refPts, tol) : snappedCores;
      segs.forEach((s, i) => {
        s.core = snappedCores[i];
        s.fly = snappedFlys[i];
        s.area = polyArea(s.core);
        s.flyArea = polyArea(s.fly);
      });
    }
    return { zones, segs };
  }
  /* strip by strip, alternating direction (the order a pilot works through them) */
  function orderPieces(pieces) {
    const c = pieces.map(p => centroid(p.poly));
    const strips = [...new Set(pieces.map(p => p.strip))].sort((a, b) => a - b);
    const out = [];
    strips.forEach((s, k) => {
      const idx = pieces.map((p, i) => i).filter(i => pieces[i].strip === s);
      idx.sort((i, j) => (k % 2 ? -1 : 1) * (c[i][0] - c[j][0]));
      for (const i of idx) out.push(pieces[i]);
    });
    return out;
  }

  // ============================================================================================
  // Ground control. GCPs frame each block, so the adjustment interpolates inside the points and
  // never extrapolates past them; QC (check) points sit in the middle of the gaps between GCPs,
  // where the block is least controlled, so the check is an honest one.
  //  1. Points placed by hand are kept as they are.
  //  2. With shared GCPs, every edge two blocks have in common carries perEdge points on the cut,
  //     inside the overlap (2: one at each end of the edge; an end on the area's outline moves in
  //     by the inset, an end where cuts meet is a junction that serves three or four blocks).
  //  3. A block still short of its count, not surrounded by its points (one side open), or with
  //     a gap wider than the density allows, gets points of its own: a k-centre layout of the
  //     gaps pushed out towards the block's edges. A compact block alone gets a broad triangle,
  //     a long one points at both ends and in the middle, a block with shared points on one side
  //     points in its open corners.
  //  4. QC points: max(minQc, GCPs / qcRatio, qcDensity * area) per block, each at the point
  //     farthest from every GCP and QC, kept well inside the block.
  // Places in `sup` (where the user moved an automatic point from) get no automatic point.
  // Points in `del` ({p, kind}: automatic points the user removed) are taken out at the end with
  // nothing put in their place, so the rest of the layout stays exactly as it was.
  // ============================================================================================
  const gcpNeed = (area, g) => Math.max(g.minGcp, g.density > 0 ? Math.round(g.density * area / 1e6) : 0);
  const OPEN_SIDE = 0.6;      // a block is framed when no part of it is farther than this x its width from its points' hull
  const CENTER_ANCHOR_MAX_ASPECT = 2.5;

  /* boundary stretches polygons A and B have in common (edges on one line that overlap), chained */
  function commonEdges(A, B, tol = 0.05) {
    const pieces = [];
    for (const ra of A) for (let i = 0, n = ra.length; i < n; i++) {
      const a = ra[i], b = ra[(i + 1) % n], L = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (L < 0.5) continue;
      const ux = (b[0] - a[0]) / L, uy = (b[1] - a[1]) / L;
      for (const rb of B) for (let j = 0, m = rb.length; j < m; j++) {
        const c = rb[j], d = rb[(j + 1) % m];
        const cx = c[0] - a[0], cy = c[1] - a[1], dx = d[0] - a[0], dy = d[1] - a[1];
        if (Math.abs(ux * cy - uy * cx) > tol || Math.abs(ux * dy - uy * dx) > tol) continue;
        const tc = ux * cx + uy * cy, td = ux * dx + uy * dy;
        const lo = Math.max(0, Math.min(tc, td)), hi = Math.min(L, Math.max(tc, td));
        if (hi - lo < 0.5) continue;
        pieces.push([[a[0] + ux * lo, a[1] + uy * lo], [a[0] + ux * hi, a[1] + uy * hi]]);
      }
    }
    const close = (p, q) => Math.abs(p[0] - q[0]) < 0.1 && Math.abs(p[1] - q[1]) < 0.1;
    const chains = [];
    while (pieces.length) {
      let ch = pieces.pop();
      for (let grew = true; grew;) {
        grew = false;
        for (let k = 0; k < pieces.length; k++) {
          const [p, q] = pieces[k], s = ch[0], e = ch[ch.length - 1];
          if (close(e, p)) ch = ch.concat([q]); else if (close(e, q)) ch = ch.concat([p]);
          else if (close(s, q)) ch = [p].concat(ch); else if (close(s, p)) ch = [q].concat(ch);
          else continue;
          pieces.splice(k, 1); grew = true; break;
        }
      }
      chains.push(ch);
    }
    return chains;
  }

  /* the shared points of step 2: the common edges [{C, L, i, j, s0, s1, k}] (the stretch s0..s1
     of polyline C between blocks i and j that may carry points, and how many it asks for) and the
     sites on them [{p, junction, on: [[edge, s], ...]}]; one junction found from several edges is
     one site, on all of them */
  function sharedSites(P, segs, g, near, geo) {
    const sites = [], edges = [];
    if (!g.shared || g.perEdge <= 0) return { edges, sites };
    const bbs = segs.map(s => bbox(s.core));
    for (let i = 0; i < segs.length; i++) for (let j = i + 1; j < segs.length; j++) {
      const a = bbs[i], b = bbs[j];
      if (a[0] > b[2] + 1 || b[0] > a[2] + 1 || a[1] > b[3] + 1 || b[1] > a[3] + 1) continue;
      const edgeIns = geo ? Math.max(geo[i].ins, geo[j].ins) : g.inset;
      for (const C of commonEdges(segs[i].core, segs[j].core)) {
        const L = lineLength(C);
        if (L < 1) continue;
        // how far an end must move along the edge to be `edgeIns` from the outline (0: a junction)
        const endIn = fromEnd => {
          const at = s => pointAt(C, fromEnd ? L - s : s).p;
          if (boundaryDist(at(0), P) >= edgeIns - 1e-6) return 0;
          let lo = 0, hi = L / 2;
          if (boundaryDist(at(hi), P) < edgeIns - 1e-6) return null;      // the edge runs along the outline
          for (let k = 0; k < 32; k++) { const m = (lo + hi) / 2; if (boundaryDist(at(m), P) >= edgeIns) hi = m; else lo = m; }
          return hi;
        };
        const e0 = endIn(false), e1 = endIn(true);
        if (e0 == null || e1 == null) continue;
        const s0 = e0, s1 = L - e1;
        if (s1 < s0) continue;
        if (s1 - s0 < near && e0 === 0 && e1 === 0) continue;   // a short stretch between two junctions: they serve it
        const k = s1 - s0 < near ? 1 : g.perEdge;
        const e = edges.push({ C, L, i, j, s0, s1, k, ins: edgeIns }) - 1;
        for (let t = 0; t < k; t++) {
          const s = k === 1 ? (s0 + s1) / 2 : s0 + (s1 - s0) * t / (k - 1);
          sites.push({ p: pointAt(C, s).p, junction: k > 1 && ((t === 0 && e0 === 0) || (t === k - 1 && e1 === 0)), ins: edgeIns, on: [[e, s]] });
        }
      }
    }
    // the same junction found from several pairs is one point; points that are merely close are
    // sorted out by the caller
    const same = Math.max(3, g.overlap / 2);
    sites.sort((a, b) => b.junction - a.junction);
    const out = [];
    for (const s of sites) {
      const q = out.find(q => Math.hypot(q.p[0] - s.p[0], q.p[1] - s.p[1]) < same);
      if (q) { q.on.push(...s.on); q.ins = Math.min(q.ins, s.ins); } else out.push(s);
    }
    return { edges, sites: out };
  }

  /* samples, centre, width and frame inset of a block. In a narrow block the distance from the area
     edge shrinks to 15 % of its width (`ins`), else its GCPs could only sit in a thin middle strip and
     never frame it; `insC` is the distance kept from the block's own edge (only keeping clear of
     unshared overlaps when the block actually borders another segment). */
  function blockShape(s, g, hasNeighbor = true) {
    const core = s.core, A = Math.max(polyArea(core), 1), b = bbox(core);
    const h = Math.max(2, Math.sqrt(A / 160));
    const S = [];
    for (let x = b[0] + h / 2; x < b[2]; x += h) for (let y = b[1] + h / 2; y < b[3]; y += h) if (inPoly([x, y], core)) S.push([x, y]);
    for (const p of core[0]) S.push(p);
    let c = centroid(core);
    if (!inPoly(c, core)) c = interiorPoint(core);
    const mr = minRect(core), W = Math.max(1, Math.min(mr.w, mr.h)), Lside = Math.max(1, Math.max(mr.w, mr.h));
    const aspect = Lside / W;
    const ins = Math.min(g.inset, 0.15 * W);
    const insC = (g.shared || !hasNeighbor) ? ins : Math.min(Math.max(ins, g.overlap / 2 + 3), 0.35 * W);
    const f = Math.min(Math.max(insC, 0.15 * W), 0.35 * W);
    return { core, S, c, W, aspect, f, h, A, ins, insC };
  }

  function placeControl(P, segs, g, pins, sup = [], del = []) {
    seed = 1;
    const areas = segs.map(s => s.area).sort((a, b) => a - b);
    const medArea = areas[areas.length >> 1] || 1;
    const typical = Math.sqrt(medArea);
    const near = Math.max(30, 2 * g.inset, 0.12 * typical);         // two shared points closer than this are one
    const supR = Math.max(30, Math.min(120, 0.08 * typical));        // no automatic point this close to where one was moved from
    const medNeed = Math.max(3, gcpNeed(medArea, g));
    const apart = g.apartMode === 'off' || (g.apartMode === 'fixed' && g.apart <= 0) ? 0
      : g.apartMode === 'fixed' ? Math.max(near, Math.min(g.apart, 0.45 * typical))
      : Math.max(near, Math.min(0.4 * typical, 0.5 * Math.sqrt(medArea / medNeed)));
    const blockApart = (i, need) => apart > 0 ? Math.min(apart, Math.max(near / 2, Math.min(0.55 * Math.sqrt(geo[i].A / Math.max(1, need)), 0.85 * geo[i].W))) : 0;
    const rMax = g.density > 0 ? 1.6 * Math.sqrt(2 / (3 * Math.sqrt(3) * g.density)) * 1000 : Infinity;
    const supItems = sup.map(q => Array.isArray(q) ? { p: q, kind: null } : q);
    const free = (p, kind = null) => !supItems.some(q => (!q.kind || !kind || q.kind === kind) && Math.hypot(p[0] - q.p[0], p[1] - q.p[1]) < supR);
    const inFly = (p, s) => inPoly(p, s.fly) || boundaryDist(p, s.fly) < 0.05;
    const bbs = segs.map(s => bbox(s.core));
    const hasNb = segs.map((_, i) => segs.length > 1 && bbs.some((b, j) => j !== i && bbTouch(bbs[i], b, 1)));
    const geo = segs.map((s, i) => blockShape(s, g, hasNb[i]));
    const members = p => {
      const m = [];
      segs.forEach((s, i) => { if (g.shared ? inFly(p, s) : inPoly(p, s.core) && boundaryDist(p, s.core) >= geo[i].insC - 1e-6) m.push(i); });
      return m;
    };
    const okSite = (p, ins = g.inset, kind = null) => inPoly(p, P) && boundaryDist(p, P) >= ins - 1e-6 && free(p, kind);
    const picked = [], gcpsOf = segs.map(() => []);
    const take = (p, m, kind, pinned) => {
      picked.push({ p, m, kind, pinned });
      if (kind === 'gcp') for (const i of m) gcpsOf[i].push(p);
    };
    const d2 = (a, b) => (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]);

    // 1. by hand
    for (const pin of pins) if (pin.kind === 'gcp') {
      const m = segs.map((s, i) => (g.shared ? inFly(pin.p, s) : inPoly(pin.p, s.core)) ? i : -1).filter(i => i >= 0);
      take(pin.p, m, 'gcp', pin.id || true);
    }
    // 2. shared points on the common edges, the ones serving most blocks first. A site closer than
    // `apart` to a point already placed (two block corners a short way apart, where the cuts of two
    // strips do not line up) is not used. Each common edge it was on that is left short of its
    // points gets one where the edge is farthest from the other points (at least `apart`).
    const { edges, sites } = sharedSites(P, segs, g, near, geo);
    const cand = sites.filter(s => okSite(s.p, s.ins, 'gcp') && !picked.some(k => k.kind === 'gcp' && k.pinned && d2(k.p, s.p) < (near / 3) ** 2))   // one placed by hand is there
      .map(s => ({ ...s, m: members(s.p) })).filter(s => s.m.length)
      .sort((a, b) => b.m.length - a.m.length || b.junction - a.junction);
    const gcpPts = () => picked.filter(k => k.kind === 'gcp');
    const crowded = p => gcpPts().some(k => !k.pinned && d2(k.p, p) < apart * apart - 1e-6);
    const serves = (k, e) => k.m.includes(edges[e].i) && k.m.includes(edges[e].j);
    cand.forEach((s, n) => { s.n = n; });
    for (const s of cand) {
      if (!apart || !crowded(s.p)) { take(s.p, s.m, 'gcp', false); continue; }
      for (const [e] of s.on) {
        const E = edges[e];
        const later = cand.filter(c => c.n > s.n && c.on.some(o => o[0] === e)).map(c => c.p);
        if (gcpPts().filter(k => serves(k, e)).length + later.length >= E.k) continue;
        const others = gcpPts().map(k => k.p).concat(later);
        let best = null, bd = apart * apart - 1e-6;
        const step = Math.max(2, (E.s1 - E.s0) / 60);
        for (let t = E.s0; t <= E.s1 + 1e-6; t += step) {
          const p = pointAt(E.C, Math.min(t, E.s1)).p;
          let d = Infinity;
          for (const q of others) d = Math.min(d, d2(p, q));
          if (d > bd && okSite(p, E.ins, 'gcp')) { bd = d; best = p; }
        }
        if (!best) continue;
        const m = members(best);
        if (m.includes(E.i) && m.includes(E.j)) take(best, m, 'gcp', false);
      }
    }
    // 3. own points
    const validOwn = (i, p) => inPoly(p, geo[i].core) && okSite(p, geo[i].ins, 'gcp') && (g.shared || boundaryDist(p, geo[i].core) >= geo[i].insC - 1e-6);
    /* Minimum geometrically achievable distance from the sharpest outer vertex of block i to any valid
       point inside the inset. Prevents acute corners (e.g. narrow diamonds/wedges where inset/sin(theta)
       exceeds 0.6*W) from making the framing threshold unsatisfiable and triggering runaway extra GCPs. */
    const cornerFloor = i => {
      const { core, S } = geo[i];
      const validS = S.filter(x => validOwn(i, x));
      if (!validS.length) return 0;
      let worst = 0;
      for (const v of core[0]) {
        let best = null, bd = Infinity;
        for (const x of validS) { const d = d2(v, x); if (d < bd) { bd = d; best = x; } }
        let lo = best, hi = v;
        for (let it = 0; it < 12; it++) {
          const m = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2];
          if (validOwn(i, m)) lo = m; else hi = m;
        }
        worst = Math.max(worst, Math.sqrt(d2(v, lo)));
      }
      return worst;
    };
    const toValid = (i, p, taken, strict = false, ap = apart) => {
      const baseSep = Math.min(near / 2, 0.25 * geo[i].W);
      const seps = [];
      if (ap > baseSep + 1e-6) seps.push(ap);
      seps.push(baseSep);
      if (!strict && 0.1 * geo[i].W < baseSep - 1e-6) seps.push(0.1 * geo[i].W);
      for (const sep of seps) {
        const fine = q => validOwn(i, q) && !taken.some(t => d2(t, q) < sep * sep);
        if (fine(p)) return p;
        let best = null, bd = Infinity;
        for (const x of geo[i].S) { const d = d2(x, p); if (d < bd && fine(x)) { bd = d; best = x; } }
        if (best && (sep !== ap || bd < (0.35 * geo[i].W) ** 2)) return best.slice();
      }
      return null;
    };
    /* Shape-dependent interior anchor GCP: active on compact blocks (aspect <= 2.5) to prevent
       vertical doming, skipped on narrow/elongated blocks where an interior point crowds sides. */
    const centerAnchor = (i, F, ap) => {
      if (geo[i].aspect > CENTER_ANCHOR_MAX_ASPECT) return null;
      const { core, S, c, h, W } = geo[i];
      const taken = g.shared ? picked.filter(k => k.kind === 'gcp').map(k => k.p) : F.slice();
      const clearance = x => {
        let d = boundaryDist(x, core);
        for (const p of taken) d = Math.min(d, 0.75 * Math.sqrt(d2(x, p)));
        return d;
      };
      const score = x => validOwn(i, x) ? clearance(x) - 0.15 * Math.sqrt(d2(x, c)) : -1;
      let best = null, bs = -Infinity;
      for (const x of S.concat([c])) {
        if (!validOwn(i, x)) continue;
        const v = score(x);
        if (v > bs) { bs = v; best = x; }
      }
      if (!best || clearance(best) < Math.min(geo[i].insC, 0.15 * W)) return null;
      // Already an existing GCP sitting near the interior center? No need for another.
      if (F.some(p => Math.sqrt(d2(p, best)) < Math.max(0.3 * W, Math.min(ap * 0.8, 0.45 * W)))) return null;
      for (let st = h / 3; st > h / 27; st /= 3) {
        let moved = true;
        while (moved) {
          moved = false;
          for (const [ox, oy] of [[st, 0], [-st, 0], [0, st], [0, -st], [st, st], [st, -st], [-st, st], [-st, -st]]) {
            const x = [best[0] + ox, best[1] + oy];
            if (!validOwn(i, x)) continue;
            const v = score(x);
            if (v > bs + 1e-9) { bs = v; best = x; moved = true; }
          }
        }
      }
      return best.slice();
    };
    const pushOut = (i, p) => {
      const { c, f, core, W, ins } = geo[i];
      const dx = p[0] - c[0], dy = p[1] - c[1], L = Math.hypot(dx, dy);
      if (L < 1e-6 * W + 0.5) return p;
      const at = t => [c[0] + dx * t, c[1] + dy * t];
      const ok = t => { const q = at(t); return inPoly(q, core) && boundaryDist(q, core) >= f - 1e-6 && okSite(q, ins, 'gcp'); };
      const step = Math.max(1, 0.01 * W) / L;
      let t = 1;
      if (!ok(t)) { while (t > step && !ok(t)) t -= step; return ok(t) ? at(t) : p; }
      while (t < 100 && ok(t + step)) t += step;
      // a point in the middle of the block (less than 30 % of the way out to the frame) stays:
      // it covers the inside, as the middle point of a long block does
      return 1 / t < 0.3 ? p : at(t);
    };
    const layout = (i, F, k, strict = false, ap = apart) => {
      const { S, c } = geo[i];
      let own = [];
      for (let t = 0; t < k; t++) {           // farthest-first seeds
        const ref = F.length + own.length ? F.concat(own) : [c];
        let best = null, bd = -1;
        for (const x of S) { let d = Infinity; for (const p of ref) d = Math.min(d, d2(x, p)); if (d > bd) { bd = d; best = x; } }
        own.push(best.slice());
      }
      for (let it = 0; it < 16; it++) {        // towards the k-centre layout: each point to the middle of what it covers
        const groups = own.map(() => []);
        for (const x of S) {
          let bi = -1, bd = Infinity;
          for (const p of F) { const d = d2(x, p); if (d < bd) { bd = d; bi = -1; } }
          own.forEach((p, j) => { const d = d2(x, p); if (d < bd) { bd = d; bi = j; } });
          if (bi >= 0) groups[bi].push(x);
        }
        let moved = 0;
        own = own.map((p, j) => { if (!groups[j].length) return p; const m = mec(groups[j]); moved += Math.hypot(m[0] - p[0], m[1] - p[1]); return [m[0], m[1]]; });
        if (moved < 0.5) break;
      }
      // When sharing is on, keep clear of neighbours' GCPs too; when sharing is off, each block owns
      // its own independent GCPs and must not be repelled out of its corners by an adjacent block.
      const out = [], taken = g.shared ? picked.filter(k => k.kind === 'gcp').map(k => k.p) : F.slice();
      for (const p of own) { const q = toValid(i, pushOut(i, p), taken.concat(out), strict, ap); if (q) out.push(q); }
      return out;
    };
    const assess = (i, G) => {
      const S = geo[i].S;
      let R = 0;
      for (const x of S) { let d = Infinity; for (const p of G) { const q = d2(x, p); if (q < d) d = q; } if (d > R) R = d; }
      R = Math.sqrt(R);
      let gap = R;
      const H = G.length >= 3 ? hull(G) : G;
      if (H.length >= 3) { gap = 0; for (const x of S) if (!inRing(x, H)) gap = Math.max(gap, boundaryDist(x, [H])); }
      else if (H.length === 2) { gap = 0; for (const x of S) gap = Math.max(gap, Math.sqrt(segDist2(x, H[0], H[1]))); }
      return { R, gap };
    };
    /* The layout pushes each frame point straight out from the middle, so it can land mid-side and
       leave a narrow frame. Slide each of the block's own frame points along the frame line to where
       the GCPs frame the block best: the smallest uncovered corner first, then the largest frame.
       A point never gets closer to another GCP than the spacing allows (or than it already was),
       and a middle point (of a long block) stays. */
    const settle = (i, F, own, ap = apart) => {
      const { core, S, f, h } = geo[i];
      if (!own.length) return own;
      const others = g.shared ? picked.filter(k => k.kind === 'gcp').map(k => k.p) : [];
      const onRim = p => boundaryDist(p, core) <= f + h + 1;
      const rim = [];
      for (const x of S) { const e = boundaryDist(x, core); if (e >= f - 1e-6 && e <= f + 1.5 * h) rim.push(x); }
      const sepFrom = (q, list) => { let d = Infinity; for (const p of list) d = Math.min(d, Math.sqrt(d2(p, q))); return d; };
      const rate = G => { const a = assess(i, G), H = G.length >= 3 ? hull(G) : null; return { gap: a.gap, R: a.R, area: H ? Math.abs(ringArea(H)) : 0 }; };
      const better = (a, b) => a.gap < b.gap - 1 || (a.gap <= b.gap + 1 && a.area > b.area * 1.01);
      let cur = own.map(p => p.slice()), now = rate(F.concat(cur));
      const Rok = Math.max(rMax, now.R);
      for (let round = 0; round < 3; round++) {
        let moved = false;
        for (let j = 0; j < cur.length; j++) {
          if (!onRim(cur[j])) continue;
          const rest = others.concat(F, cur.filter((_, k) => k !== j));
          const needSep = Math.min(ap > 0 ? ap : near / 2, sepFrom(cur[j], rest));
          for (const x of rim) {
            if (!validOwn(i, x) || sepFrom(x, rest) < needSep - 1e-6) continue;
            const G = cur.slice(); G[j] = x.slice();
            const r = rate(F.concat(G));
            if (r.R <= Rok + 1e-6 && better(r, now)) { cur = G; now = r; moved = true; }
          }
        }
        if (!moved) break;
      }
      return cur;
    };
    const short = segs.map(() => 0);
    segs.forEach((s, i) => {
      const F = gcpsOf[i].slice(), need = gcpNeed(s.area, g);
      if (need === 0 && F.length === 0) return;
      const ap = blockApart(i, need);
      const floor = cornerFloor(i);
      const padF = Math.max(15, 0.15 * geo[i].W);
      const gapLim = Math.max(OPEN_SIDE * geo[i].W, floor + padF);
      const rLim = Math.max(rMax, floor + padF);
      const done = G => G.length >= need && (G.length < 1 || (a => a.gap <= gapLim + 1e-6 && a.R <= rLim + 1e-6)(assess(i, G)));
      if (done(F)) return;
      const k0 = Math.max(1, need - F.length);
      // With 4+ GCPs and center-anchoring on, keep one interior anchor (preventing vertical doming)
      // provided the remaining 3+ points still frame the block without leaving an open corner.
      const placeK = (k, strict) => {
        const plain = settle(i, F, layout(i, F, k, strict, ap), ap);
        if (g.centerGcp && F.length + k >= 4 && k >= 1) {
          const anchor = centerAnchor(i, F, ap);
          if (anchor) {
            const anchored = k === 1 ? [anchor]
              : [anchor].concat(settle(i, F.concat([anchor]), layout(i, F.concat([anchor]), k - 1, strict, ap), ap));
            const aM = assess(i, F.concat(anchored)), pM = assess(i, F.concat(plain));
            if (anchored.length === k && aM.gap <= Math.max(gapLim + 1e-6, pM.gap + 5)) return anchored;
          }
        }
        return plain;
      };
      let bestOwn = placeK(k0, false);
      let bestM = assess(i, F.concat(bestOwn));
      if (!done(F.concat(bestOwn)) && bestOwn.length >= k0) {
        for (let k = k0 + 1; k <= k0 + 6; k++) {
          const candOwn = placeK(k, true);
          if (candOwn.length < k) break;
          const m = assess(i, F.concat(candOwn));
          const improvedGap = bestM.gap > gapLim + 1e-6 && m.gap < bestM.gap * 0.92;
          const improvedR = bestM.R > rLim + 1e-6 && m.R < bestM.R * 0.92;
          if (!improvedGap && !improvedR) break;
          bestOwn = candOwn; bestM = m;
          if (done(F.concat(bestOwn))) break;
        }
      }
      for (const p of bestOwn) take(p, members(p), 'gcp', false);
    });
    segs.forEach((s, i) => { short[i] = Math.max(0, gcpNeed(s.area, g) - gcpsOf[i].length); });

    // 4. QC points
    const qcIn = segs.map(() => 0);
    for (const pin of pins) if (pin.kind === 'qc') {
      const i = segs.findIndex(s => inPoly(pin.p, s.core));
      take(pin.p, i >= 0 ? [i] : [], 'qc', pin.id || true);
      if (i >= 0) qcIn[i]++;
    }
    // Each QC sits inside the frame of its block's GCPs (their hull): a check point outside it would
    // test extrapolation, not the adjustment. Its clearance is how far it is from the GCPs, the frame
    // and the block edge. Among the spots with at least 60 % of the best clearance, it goes as far from
    // every other QC (of this block and its neighbours) as it can, up to about the spacing the
    // block's QC count allows; past that, the clearer spot wins, so a lone QC stays central.
    const gcpAll = picked.filter(k => k.kind === 'gcp').map(k => k.p);
    const qcPts = () => picked.filter(k => k.kind === 'qc').map(k => k.p);
    const spots = segs.map((s, i) => {
      const nG = gcpsOf[i].length;
      const need = Math.max(g.minQc, g.qcRatio > 0 ? Math.round(nG / g.qcRatio) : 0, Math.ceil(g.qcDensity * s.area / 1e6 - 1e-9));
      const { core, S, h, A } = geo[i];
      const G = gcpsOf[i], H = G.length >= 3 ? hull(G) : null;
      let frame = H && H.length >= 3 && Math.abs(ringArea(H)) > 0.12 * A ? [H] : null;
      let edgeMin = geo[i].insC;
      const clear = x => {
        if (!inPoly(x, core) || !okSite(x, geo[i].ins, 'qc')) return -1;
        const e = boundaryDist(x, core);
        if (e < edgeMin - 1e-6) return -1;
        let d = 1.5 * e;
        if (frame) { if (!inPoly(x, frame)) return -1; d = Math.min(d, 2 * boundaryDist(x, frame)); }
        for (const p of gcpAll) d = Math.min(d, Math.sqrt(d2(x, p)));
        return d;
      };
      let top = -1;
      for (let pass = 0; pass < 3 && top < 0; pass++) {
        if (pass === 1) frame = null;           // no room in the frame: anywhere in the block
        else if (pass === 2) edgeMin = geo[i].ins;
        for (const x of S) top = Math.max(top, clear(x));
      }
      return { need, S, h, clear, top, cap: 0.75 * Math.sqrt(A / Math.max(1, need)) };
    });
    const qcSpot = (sp, Q) => {
      if (sp.top < 0) return null;
      const score = x => {
        const c = sp.clear(x);
        if (c < 0 || c < 0.6 * sp.top - 1e-9) return -1;
        let q = sp.cap;
        for (const p of Q) q = Math.min(q, Math.sqrt(d2(x, p)));
        return q + 0.25 * c;
      };
      let best = null, bs = -1;
      for (const x of sp.S) { const v = score(x); if (v > bs) { bs = v; best = x; } }
      if (!best) return null;
      for (let st = sp.h / 3; st > sp.h / 30; st /= 3) {       // settle it between the samples
        let moved = true;
        while (moved) {
          moved = false;
          for (const [ox, oy] of [[st, 0], [-st, 0], [0, st], [0, -st], [st, st], [st, -st], [-st, st], [-st, -st]]) {
            const x = [best[0] + ox, best[1] + oy], v = score(x);
            if (v > bs + 1e-9) { bs = v; best = x; moved = true; }
          }
        }
      }
      return best.slice();
    };
    spots.forEach((sp, i) => {
      for (let q = qcIn[i]; q < sp.need; q++) {
        const x = qcSpot(sp, qcPts());
        if (!x) break;
        take(x, [i], 'qc', false);
      }
    });
    // the first QCs were placed before their neighbours: place each again, knowing all the others
    const autoQc = picked.filter(k => k.kind === 'qc' && !k.pinned && k.m.length === 1);
    for (let round = 0; round < 2; round++) for (const k of autoQc) {
      const x = qcSpot(spots[k.m[0]], picked.filter(o => o.kind === 'qc' && o !== k).map(o => o.p));
      if (x) k.p = x;
    }
    // 5. automatic points removed by hand: the nearest of the same kind within supR of each goes
    const removed = segs.map(() => ({ gcp: 0, qc: 0 }));
    for (const d of del) {
      let bi = -1, bd = supR * supR;
      picked.forEach((k, j) => { if (!k.pinned && !k.gone && (!d.kind || k.kind === d.kind)) { const q = d2(k.p, d.p); if (q < bd) { bd = q; bi = j; } } });
      if (bi < 0) continue;
      const k = picked[bi];
      k.gone = true;
      for (const i of k.m) removed[i][k.kind]++;
      if (k.kind === 'gcp') for (const i of k.m) gcpsOf[i] = gcpsOf[i].filter(p => p !== k.p);
    }
    segs.forEach((s, i) => { short[i] = Math.max(0, gcpNeed(s.area, g) - gcpsOf[i].length); });
    return { points: picked.filter(k => !k.gone), short, removed };
  }

  // ============================================================================================
  // RTK / PPK base stations: groups of segments that fit in the base's range, each base at the
  // centre of the smallest circle round its segments.
  // ============================================================================================
  function mec(pts) {                     // smallest enclosing circle, Welzl (iterative, shuffled)
    const p = pts.slice();
    for (let i = p.length - 1; i > 0; i--) { const j = Math.floor(rand() * (i + 1)); [p[i], p[j]] = [p[j], p[i]]; }
    let c = null;
    const inC = (q, cc) => cc && Math.hypot(q[0] - cc[0], q[1] - cc[1]) <= cc[2] + 1e-7;
    const two = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.hypot(a[0] - b[0], a[1] - b[1]) / 2];
    const three = (a, b, q) => {
      const ax = a[0], ay = a[1], bx = b[0] - ax, by = b[1] - ay, cx = q[0] - ax, cy = q[1] - ay;
      const d = 2 * (bx * cy - by * cx);
      if (Math.abs(d) < 1e-12) { const all = [two(a, b), two(a, q), two(b, q)]; return all.sort((u, v) => v[2] - u[2])[0]; }
      const ux = (cy * (bx * bx + by * by) - by * (cx * cx + cy * cy)) / d, uy = (bx * (cx * cx + cy * cy) - cx * (bx * bx + by * by)) / d;
      return [ux + ax, uy + ay, Math.hypot(ux, uy)];
    };
    for (let i = 0; i < p.length; i++) {
      if (inC(p[i], c)) continue;
      c = [p[i][0], p[i][1], 0];
      for (let j = 0; j < i; j++) {
        if (inC(p[j], c)) continue;
        c = two(p[i], p[j]);
        for (let k = 0; k < j; k++) if (!inC(p[k], c)) c = three(p[i], p[j], p[k]);
      }
    }
    return c || [0, 0, 0];
  }
  let seed = 1;
  const rand = () => { seed = (seed * 16807) % 2147483647; return (seed - 1) / 2147483646; };

  function placeBases(segPts, range) {
    seed = 1;
    const n = segPts.length, left = new Set(segPts.map((_, i) => i)), bases = [];
    const all = segPts.flat();
    const mid = all.reduce((s, p) => [s[0] + p[0] / all.length, s[1] + p[1] / all.length], [0, 0]);
    const ctr = segPts.map(ps => ps.reduce((s, p) => [s[0] + p[0] / ps.length, s[1] + p[1] / ps.length], [0, 0]));
    while (left.size) {
      let s0 = -1, far = -1;
      for (const i of left) { const d = Math.hypot(ctr[i][0] - mid[0], ctr[i][1] - mid[1]); if (d > far) { far = d; s0 = i; } }
      const group = [s0];
      left.delete(s0);
      let circle = mec(segPts[s0]);
      for (;;) {
        let bi = -1, bc = null;
        for (const i of left) {
          if (Math.hypot(ctr[i][0] - circle[0], ctr[i][1] - circle[1]) > 2 * range) continue;
          const c = mec(group.flatMap(g => segPts[g]).concat(segPts[i]));
          if (c[2] <= range && (!bc || c[2] < bc[2])) { bc = c; bi = i; }
        }
        if (bi < 0) break;
        group.push(bi); left.delete(bi); circle = bc;
      }
      bases.push({ p: [circle[0], circle[1]], r: circle[2], segs: group, over: circle[2] > range + 1e-6 });
    }
    void n;
    return bases;
  }

  // ============================================================================================
  // Flight estimate for a mapping (area) mission: parallel lines along the segment's long axis.
  // ============================================================================================
  const CAMERAS = {
    p1_35: { label: 'Zenmuse P1, 35 mm', w: 35.9, h: 24.0, f: 35, px: 8192, interval: 0.7 },
    p1_24: { label: 'Zenmuse P1, 24 mm', w: 35.9, h: 24.0, f: 24, px: 8192, interval: 0.7 },
    p1_50: { label: 'Zenmuse P1, 50 mm', w: 35.9, h: 24.0, f: 50, px: 8192, interval: 0.7 },
    m3e: { label: 'Mavic 3 Enterprise', w: 17.3, h: 13.0, f: 12.29, px: 5280, interval: 0.7 },
    m4e: { label: 'Matrice 4E, wide', w: 17.3, h: 13.0, f: 12.29, px: 5280, interval: 0.5 },
    p4r: { label: 'Phantom 4 RTK', w: 13.2, h: 8.8, f: 8.8, px: 5472, interval: 2.0 },
  };
  function cameraOf(f) {
    if (f.camera === 'custom') return { label: 'Custom', w: +f.sw, h: +f.sh, f: +f.focal, px: +f.px, interval: +f.interval };
    return CAMERAS[f.camera] || CAMERAS.p1_35;
  }
  function flightParams(f) {
    const cam = cameraOf(f);
    const alt = Math.max(1, +f.alt || 100);
    const w = Math.max(0.1, +cam.w || 35.9), h = Math.max(0.1, +cam.h || 24), focal = Math.max(0.1, +cam.f || 35);
    const px = Math.max(1, +cam.px || 8192), interval = Math.max(0.01, +cam.interval || 0.7);
    const side = Math.max(0, Math.min(99, +f.side || 0)), front = Math.max(0, Math.min(99, +f.front || 0));
    const across = alt * w / focal, along = alt * h / focal;
    const lineSp = Math.max(0.1, across * (1 - side / 100)), shotSp = Math.max(0.1, along * (1 - front / 100));
    const speed = Math.max(1, Math.min(Math.max(1, +f.speed || 15), shotSp / interval));
    return { cam, gsd: alt * w / px / focal * 100, across, along, lineSp, shotSp, speed };
  }
  function estimateFlight(Q, f, fp) {
    fp = fp || flightParams(f);
    const mr = minRect(Q);
    const ang = mr.w >= mr.h ? mr.ang : mr.ang + Math.PI / 2;
    const R = rotatePoly(Q, ang), b = bbox(R), V = b[3] - b[1];
    const nl = Math.max(1, Math.ceil(V / fp.lineSp - 1e-9));
    let len = 0, shots = 0;
    for (let j = 0; j < nl; j++) {
      const v = b[1] + V * (j + 0.5) / nl;
      const xs = [];
      for (const ring of R) for (let i = 0, n = ring.length, k = n - 1; i < n; k = i++) {
        const a = ring[k], c = ring[i];
        if ((a[1] > v) !== (c[1] > v)) xs.push(a[0] + (v - a[1]) * (c[0] - a[0]) / (c[1] - a[1]));
      }
      if (xs.length < 2) continue;
      const L = Math.max(...xs) - Math.min(...xs) + fp.along;  // a photo beyond each end
      len += L;
      shots += Math.ceil(L / fp.shotSp) + 1;
    }
    len += (nl - 1) * fp.lineSp;
    const sec = len / fp.speed + nl * f.turn + f.overhead * 60;
    const az = ((90 - ang * R2D) % 180 + 180) % 180;
    return { minutes: sec / 60, lines: nl, km: len / 1000, photos: shots, course: az };
  }
  /* A corridor (linear) mission: passes along the centre line, as many as the corridor width
     needs at the line spacing, each a photo footprint longer than the line. */
  function estimateCorridor(Lfly, f, fp, width) {
    fp = fp || flightParams(f);
    const passes = Math.max(1, Math.ceil(width / fp.lineSp - 1e-9));
    const len = lineLength(Lfly) + fp.along;
    const total = passes * len + (passes - 1) * fp.lineSp;
    const sec = total / fp.speed + passes * f.turn + f.overhead * 60;
    const a = Lfly[0], b = Lfly[Lfly.length - 1];
    const az = ((Math.atan2(b[0] - a[0], b[1] - a[1]) * R2D) % 180 + 180) % 180;
    return { minutes: sec / 60, lines: passes, km: total / 1000, photos: passes * (Math.ceil(len / fp.shotSp) + 1), course: az };
  }
  /* a polyline moved sideways by d (left of the direction of travel), mitred at the vertices */
  function offsetLine(L, d) {
    const n = L.length, out = [];
    const nrm = i => { const a = L[i], b = L[i + 1], l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1; return [-(b[1] - a[1]) / l, (b[0] - a[0]) / l]; };
    for (let i = 0; i < n; i++) {
      const n0 = i > 0 ? nrm(i - 1) : nrm(0), n1 = i < n - 1 ? nrm(i) : nrm(n - 2);
      let mx = n0[0] + n1[0], my = n0[1] + n1[1];
      const ml = Math.hypot(mx, my) || 1;
      mx /= ml; my /= ml;
      const k = Math.max(0.3, mx * n1[0] + my * n1[1]);
      out.push([L[i][0] + mx * d / k, L[i][1] + my * d / k]);
    }
    return out;
  }
  /* the passes of a corridor mission for drawing: centre line (lon/lat) -> [[lon, lat], ...] per pass */
  function corridorLines(lineLL, width, q) {
    q = { ...DEFAULTS, ...q };
    const fp = flightParams(q);
    const fr = localFrame(lineLL[0][0], lineLL[0][1]);
    const L = lineLL.map(p => fr.fwd(p[0], p[1]));
    const passes = Math.max(1, Math.ceil(width / fp.lineSp - 1e-9));
    const out = [];
    for (let j = 0; j < passes; j++) {
      const d = (j + 0.5) * width / passes - width / 2;
      const P = offsetLine(L, d).map(p => fr.inv(p[0], p[1]));
      out.push(j % 2 ? P.reverse() : P);
    }
    return out;
  }
  // ============================================================================================
  // Corridors (line features): equal pieces of at most maxLen, a buffer of width w with square
  // ends, each piece reaching overlap/2 past the joint; GCPs zig-zag from side to side.
  // ============================================================================================
  function lineLength(L) { let s = 0; for (let i = 1; i < L.length; i++) s += Math.hypot(L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1]); return s; }
  function subLine(L, s0, s1) {          // the part of polyline L between chainages s0 and s1
    const out = [];
    let acc = 0;
    const at = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    for (let i = 1; i < L.length; i++) {
      const a = L[i - 1], b = L[i], d = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (d === 0) continue;
      const e0 = acc, e1 = acc + d;
      if (e1 >= s0 && e0 <= s1) {
        if (!out.length) out.push(at(a, b, Math.max(0, (s0 - e0) / d)));
        if (e1 <= s1) out.push(b); else { out.push(at(a, b, (s1 - e0) / d)); break; }
      }
      acc = e1;
    }
    return cleanLine(out, 1e-9).length >= 2 ? out : null;
  }
  function pointAt(L, s) {
    let acc = 0;
    for (let i = 1; i < L.length; i++) {
      const a = L[i - 1], b = L[i], d = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (acc + d >= s && d > 0) { const t = (s - acc) / d; return { p: [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], dir: [(b[0] - a[0]) / d, (b[1] - a[1]) / d] }; }
      acc += d;
    }
    const a = L[L.length - 2], b = L[L.length - 1], d = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return { p: b.slice(), dir: [(b[0] - a[0]) / d, (b[1] - a[1]) / d] };
  }
  /* buffer of a polyline: offset both sides with mitred joins (bevelled when sharp), square ends
     extended by e0 / e1; loops on the inner side of tight bends are cut out */
  function bufferLine(L, h, e0, e1) {
    L = cleanLine(L, 1e-9);
    if (L.length < 2) return null;
    const n = L.length;
    const dirs = [];
    for (let i = 1; i < n; i++) { const d = Math.hypot(L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1]); dirs.push([(L[i][0] - L[i - 1][0]) / d, (L[i][1] - L[i - 1][1]) / d]); }
    const P0 = [L[0][0] - dirs[0][0] * e0, L[0][1] - dirs[0][1] * e0];
    const dl = dirs[dirs.length - 1];
    const Pn = [L[n - 1][0] + dl[0] * e1, L[n - 1][1] + dl[1] * e1];
    const pts = [P0, ...L.slice(1, n - 1), Pn];
    const side = sgn => {
      const out = [];
      for (let i = 0; i < n; i++) {
        const p = pts[i];
        const nrm = d => [-d[1] * sgn, d[0] * sgn];
        if (i === 0 || i === n - 1) { const m = nrm(dirs[i === 0 ? 0 : n - 2]); out.push([p[0] + m[0] * h, p[1] + m[1] * h]); continue; }
        const a = nrm(dirs[i - 1]), b = nrm(dirs[i]);
        const bis = [a[0] + b[0], a[1] + b[1]], lb = Math.hypot(...bis);
        const cosHalf = lb / 2;
        if (cosHalf > 0.35) out.push([p[0] + bis[0] / lb * h / cosHalf, p[1] + bis[1] / lb * h / cosHalf]);
        else { out.push([p[0] + a[0] * h, p[1] + a[1] * h]); out.push([p[0] + b[0] * h, p[1] + b[1] * h]); }
      }
      return out;
    };
    const left = uncross(side(1)), right = uncross(side(-1));
    const ring = right.concat(left.reverse());
    const r = cleanRing(ring, 1e-9);
    return ringArea(r) > 0 ? [r] : [r.reverse()];
  }
  function uncross(pl) {                  // remove self-loops of an open polyline
    let pts = pl.slice();
    for (let guard = 0; guard < 50; guard++) {
      let hit = null;
      outer: for (let i = 0; i + 1 < pts.length; i++) for (let j = i + 2; j + 1 < pts.length; j++) {
        const x = segX(pts[i], pts[i + 1], pts[j], pts[j + 1]);
        if (x) { hit = { i, j, x }; break outer; }
      }
      if (!hit) break;
      pts = pts.slice(0, hit.i + 1).concat([hit.x], pts.slice(hit.j + 1));
    }
    return pts;
  }
  function segX(a, b, c, d) {
    const r = [b[0] - a[0], b[1] - a[1]], s = [d[0] - c[0], d[1] - c[1]];
    const den = r[0] * s[1] - r[1] * s[0];
    if (Math.abs(den) < 1e-12) return null;
    const t = ((c[0] - a[0]) * s[1] - (c[1] - a[1]) * s[0]) / den, u = ((c[0] - a[0]) * r[1] - (c[1] - a[1]) * r[0]) / den;
    return t > 1e-9 && t < 1 - 1e-9 && u > 1e-9 && u < 1 - 1e-9 ? [a[0] + t * r[0], a[1] + t * r[1]] : null;
  }

  function planCorridor(L, c) {
    const total = lineLength(L), h = c.width / 2, half = c.overlap / 2;
    let n = Math.max(1, Math.ceil((total + 2 * h) / c.maxLen - 1e-9));
    for (let it = 0; it < 50; it++) {
      const piece = total / n;
      const longest = piece + (n === 1 ? 2 * h : n === 2 ? h + half : 2 * half);
      if (longest <= c.maxLen * 1.0001) break;
      n++;
    }
    const segs = [], step = total / n;
    for (let k = 0; k < n; k++) {
      const s0 = k * step, s1 = (k + 1) * step;
      const sub = subLine(L, s0, s1);
      if (!sub) continue;
      const core = bufferLine(sub, h, k === 0 ? h : 0, k === n - 1 ? h : 0);
      const flyLine = subLine(L, Math.max(0, s0 - half), Math.min(total, s1 + half));
      const fly = bufferLine(flyLine, h, k === 0 ? h : 0, k === n - 1 ? h : 0);
      const caps = (k === 0 ? h : 0) + (k === n - 1 ? h : 0);
      segs.push({ core, fly: fly || core, area: polyArea(core), flyArea: polyArea(fly || core), s0, s1, line: sub, flyLine, len: s1 - s0 + caps });
    }
    // GCPs: zig-zag at the chosen spacing, a point at each significant bend, joints shared
    const pts = [];
    const off = Math.max(0, h - c.inset);
    const nG = Math.max(2, Math.ceil(total / c.spacing - 1e-9) + 1);
    for (let j = 0; j < nG; j++) {
      const s = Math.min(total, j * total / (nG - 1));
      const q = pointAt(L, s), sg = j % 2 ? -1 : 1;
      pts.push({ s, p: [q.p[0] - q.dir[1] * off * sg, q.p[1] + q.dir[0] * off * sg] });
    }
    let acc = 0;
    for (let i = 1; i + 1 < L.length; i++) {
      acc += Math.hypot(L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1]);
      const d1 = [L[i][0] - L[i - 1][0], L[i][1] - L[i - 1][1]], d2 = [L[i + 1][0] - L[i][0], L[i + 1][1] - L[i][1]];
      const turn = Math.abs(Math.atan2(d1[0] * d2[1] - d1[1] * d2[0], d1[0] * d2[0] + d1[1] * d2[1]));
      if (turn < c.bend * D2R) continue;
      if (pts.some(q => Math.abs(q.s - acc) < c.spacing / 3)) {
        const near = pts.reduce((b, q) => Math.abs(q.s - acc) < Math.abs(b.s - acc) ? q : b);
        near.s = acc; near.p = L[i].slice();
      } else pts.push({ s: acc, p: L[i].slice() });
    }
    pts.sort((a, b) => a.s - b.s);
    const member = (q) => segs.map((g, i) => i).filter(i => c.shared
      ? (q.s >= segs[i].s0 - half - 1e-6 && q.s <= segs[i].s1 + half + 1e-6)
      : ((i === 0 || q.s >= segs[i].s0 + c.inset) && (i === n - 1 || q.s <= segs[i].s1 - c.inset) && q.s >= segs[i].s0 - 1e-6 && q.s <= segs[i].s1 + 1e-6));
    let picked = pts.map(q => ({ p: q.p, s: q.s, m: member(q), kind: 'gcp' })).filter(q => q.m.length);
    if (c.shared) {                       // a shared point at each joint
      for (let k = 1; k < n; k++) {
        const s = k * step;
        if (!picked.some(q => Math.abs(q.s - s) < c.spacing / 4)) { const q = pointAt(L, s); picked.push({ p: q.p, s, m: [k - 1, k], kind: 'gcp' }); }
      }
    }
    // top up segments that still have fewer than minGcp: insert at the middle of the largest gap
    segs.forEach((g, i) => {
      let have = picked.filter(q => q.kind === 'gcp' && q.m.includes(i)).length;
      const lo = c.shared || i === 0 ? g.s0 : Math.min((g.s0 + g.s1) / 2, g.s0 + c.inset);
      const hi = c.shared || i === n - 1 ? g.s1 : Math.max((g.s0 + g.s1) / 2, g.s1 - c.inset);
      for (let t = 0; have < c.minGcp && t < 50; t++) {
        const ss = picked.filter(q => q.kind === 'gcp' && q.m.includes(i)).map(q => q.s).concat([lo, hi]).sort((a, b) => a - b);
        let gap = -1, at = (lo + hi) / 2;
        for (let k = 1; k < ss.length; k++) if (ss[k] - ss[k - 1] > gap) { gap = ss[k] - ss[k - 1]; at = (ss[k] + ss[k - 1]) / 2; }
        if (gap < 1e-3 && have > 0) break;
        const q = pointAt(L, at), sg = have % 2 ? -1 : 1;
        picked.push({ p: [q.p[0] - q.dir[1] * off * sg, q.p[1] + q.dir[0] * off * sg], s: at, m: [i], kind: 'gcp' });
        have++;
      }
    });
    // QC: on the centre line in the largest gap of each segment
    segs.forEach((g, i) => {
      const nGcp = picked.filter(q => q.kind === 'gcp' && q.m.includes(i)).length;
      const needQc = Math.max(c.minQc, c.qcRatio > 0 ? Math.round(nGcp / c.qcRatio) : 0, Math.ceil((c.qcDensity || 0) * g.area / 1e6 - 1e-9));
      for (let t = 0; t < needQc; t++) {
        const ss = picked.filter(q => q.m.includes(i)).map(q => q.s).concat([g.s0, g.s1]).sort((a, b) => a - b);
        let gap = 0, at = (g.s0 + g.s1) / 2;
        for (let k = 1; k < ss.length; k++) if (ss[k] - ss[k - 1] > gap) { gap = ss[k] - ss[k - 1]; at = (ss[k] + ss[k - 1]) / 2; }
        picked.push({ p: pointAt(L, at).p, s: at, m: [i], kind: 'qc' });
      }
    });
    return { segs, points: picked.map(q => ({ p: q.p, m: q.m, kind: q.kind, pinned: false })) };
  }

  // ============================================================================================
  // The whole plan. features: reader output (lon/lat); params: see DEFAULTS.
  // ============================================================================================
  const DEFAULTS = {
    area: 0.8, mode: 'target', maxLen: 2000, overlap: 20, offcut: 30, angleMode: 'auto', angle: 0, zones: true, align: true, regular: false, regTol: 100,
    density: 0, minGcp: 3, minQc: 1, qcRatio: 5, qcDensity: 0, inset: 60, shared: true, sharedPerEdge: 2, gcpApartMode: 'auto', gcpApart: 500, centerGcp: true,
    corridorWidth: 100, gcpSpacing: 400, bend: 25,
    bases: true, baseRange: 2.0,
    camera: 'p1_35', alt: 100, front: 80, side: 70, speed: 15, turn: 6, overhead: 2.5,
    sw: 35.9, sh: 24, focal: 35, px: 8192, interval: 0.7,
  };

  function partFrame(rings) {
    const r = rings[0];
    const lonRef = r[0][0];
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const p of r) {
      let d = ((p[0] - lonRef + 180) % 360 + 360) % 360 - 180;
      const x = lonRef + d;
      if (x < x0) x0 = x; if (x > x1) x1 = x;
      if (p[1] < y0) y0 = p[1]; if (p[1] > y1) y1 = p[1];
    }
    let lon0 = (x0 + x1) / 2;
    lon0 = ((lon0 + 180) % 360 + 360) % 360 - 180;
    return localFrame(lon0, (y0 + y1) / 2);
  }

  /* params -> segmentation options (o) and control options (g) */
  function optionsOf(q) {
    const o = {
      T: Math.max(0.001, +q.area) * 1e6, mode: q.mode in COUNT ? q.mode : 'min', maxLen: Math.max(50, +q.maxLen),
      overlap: Math.max(0, +q.overlap), offcut: Math.max(0, Math.min(1, +q.offcut / 100)), zones: !!q.zones, align: q.align !== false,
      angle: q.angleMode === 'fixed' ? ((90 - (+q.angle || 0)) % 180 + 180) % 180 * D2R : null,
    };
    const apartVal = Math.max(0, +q.gcpApart || 0);
    const apartMode = apartVal === 0 ? 'off' : (q.gcpApartMode === 'fixed' ? 'fixed' : 'auto');
    const g = {
      density: Math.max(0, +q.density), minGcp: Math.max(0, Math.round(+q.minGcp)), minQc: Math.max(0, Math.round(+q.minQc)),
      qcDensity: Math.max(0, +q.qcDensity || 0), inset: Math.max(0, +q.inset), shared: !!q.shared, overlap: o.overlap,
      qcRatio: Math.max(0, +q.qcRatio || 0), apart: apartVal, apartMode, centerGcp: q.centerGcp !== false,
      perEdge: Math.max(0, Math.min(9, Math.round(q.sharedPerEdge == null ? 2 : +q.sharedPerEdge))),
    };
    return { o, g };
  }

  // ============================================================================================
  // Regularised outline (experimental). A simpler outline round a part that never cuts into it,
  // so no part of the scope is lost. Small notches are filled (a cut straight across) and small
  // kinks squared off (the edges either side extended until they meet), smallest first, while the
  // outline moves out by no more than `tol`; slanted edges stay straight. A part that then nearly
  // fills its smallest bounding rectangle becomes that rectangle. The added area is reported.
  // ============================================================================================
  function simplifyOut(ring, tol) {          // ring counter-clockwise
    let r = ring.map(p => p.slice());
    const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const off = (p, a, b) => { const L = Math.hypot(b[0] - a[0], b[1] - a[1]); return L ? Math.abs(cr(a, b, p)) / L : Math.hypot(p[0] - a[0], p[1] - a[1]); };
    // the area an operation adds (triangle tri) holds no other vertex, and its new edges cross no edge
    const ok = (tri, used, fresh) => {
      const n = r.length;
      const tx0 = Math.min(tri[0][0], tri[1][0], tri[2][0]), tx1 = Math.max(tri[0][0], tri[1][0], tri[2][0]);
      const ty0 = Math.min(tri[0][1], tri[1][1], tri[2][1]), ty1 = Math.max(tri[0][1], tri[1][1], tri[2][1]);
      for (let k = 0; k < n; k++) {
        if (used.has(k)) continue;
        const p = r[k];
        if (p[0] >= tx0 && p[0] <= tx1 && p[1] >= ty0 && p[1] <= ty1 && inRing(p, tri)) return false;
      }
      for (let k = 0; k < n; k++) {
        const k2 = (k + 1) % n;
        if (used.has(k) || used.has(k2)) continue;
        const p = r[k], q = r[k2];
        const ex0 = Math.min(p[0], q[0]), ex1 = Math.max(p[0], q[0]), ey0 = Math.min(p[1], q[1]), ey1 = Math.max(p[1], q[1]);
        for (const [a, b] of fresh) {
          if (Math.max(a[0], b[0]) < ex0 || Math.min(a[0], b[0]) > ex1 || Math.max(a[1], b[1]) < ey0 || Math.min(a[1], b[1]) > ey1) continue;
          if (segX(a, b, p, q)) return false;
        }
      }
      return true;
    };
    for (let guard = 0; guard < 20000 && r.length > 3; guard++) {
      const n = r.length, cand = [];
      for (let i = 0; i < n; i++) {
        const ia = (i - 1 + n) % n, ib = (i + 1) % n, ic = (i + 2) % n;
        const a = r[ia], v = r[i], b = r[ib], c = r[ic];
        if (cr(a, v, b) <= 0) {                                    // a notch at v: cut across it
          const dev = off(v, a, b);
          if (dev <= tol) cand.push({ dev, i, tri: [a, v, b], used: new Set([ia, i, ib]), fresh: [[a, b]], drop: [i] });
        } else if (n > 4 && cr(v, b, c) > 0) {                     // a short edge v-b between two corners: extend its neighbours
          const d1 = [v[0] - a[0], v[1] - a[1]], d2 = [b[0] - c[0], b[1] - c[1]], w = [b[0] - v[0], b[1] - v[1]];
          const den = d1[0] * d2[1] - d1[1] * d2[0];
          if (Math.abs(den) < 1e-12) continue;
          const t = (w[0] * d2[1] - w[1] * d2[0]) / den, u = (w[0] * d1[1] - w[1] * d1[0]) / den;
          if (!(t > 0 && u > 0)) continue;
          const X = [v[0] + t * d1[0], v[1] + t * d1[1]], dev = off(X, v, b);
          if (dev <= tol) cand.push({ dev, i, X, tri: [v, X, b], used: new Set([ia, i, ib, ic]), fresh: [[a, X], [X, c]], drop: [i, ib] });
        }
      }
      cand.sort((x, y) => x.dev - y.dev);
      const op = cand.find(o => ok(o.tri, o.used, o.fresh));
      if (!op) break;
      if (op.X) { r[op.i] = op.X; r.splice(op.drop[1], 1); } else r.splice(op.i, 1);
    }
    return r;
  }
  function regularize(P, tol, rectGain = 0.06) {
    const outer = simplifyOut(P[0], Math.max(1, tol));
    const S = normalize([outer, ...P.slice(1).filter(h => h.every(p => inRing(p, outer)))]);
    if (!S.length) return null;
    const mr = minRect(S);
    if (mr.area <= polyArea([P[0]]) * (1 + rectGain)) {        // the outer ring alone: holes stay holes
      const b = bbox(rotatePoly(S, mr.ang));
      const r = unrotatePoly([[[b[0], b[1]], [b[2], b[1]], [b[2], b[3]], [b[0], b[3]]]], mr.ang)[0];
      // the rectangle too may move the outline out by at most tol; holes stay
      let far = 0;
      for (let i = 0; i < 4; i++) {
        const a = r[i], c = r[(i + 1) % 4];
        for (let t = 0; t <= 1; t += 1 / 32) far = Math.max(far, boundaryDist([a[0] + t * (c[0] - a[0]), a[1] + t * (c[1] - a[1])], [S[0]]));
      }
      if (far <= Math.max(1, tol) + 1e-6) return { P: normalize([r, ...S.slice(1)]), how: 'rectangle' };
    }
    return S[0].length < P[0].length ? { P: S, how: 'simplified' } : null;
  }

  /* Segments of one feature part (cached by the caller): {kind, frame, P | L, zones, segs} */
  function segmentPart(kind, rings, q) {
    const { o, g } = optionsOf(q);
    const frame = partFrame(kind === 'line' ? [rings] : rings);
    if (kind === 'line') {
      const L = cleanLine(rings.map(p => frame.fwd(p[0], p[1])), 1e-6);
      if (L.length < 2 || lineLength(L) < 1e-3) return { kind, frame, L, zones: [], segs: [], problem: 'route has zero length' };
      const c = { width: Math.max(1, +q.corridorWidth), maxLen: o.maxLen, overlap: o.overlap, spacing: Math.max(20, +q.gcpSpacing),
        inset: Math.max(0, Math.min(+q.inset, +q.corridorWidth / 2)), bend: +q.bend || 25, shared: !!q.shared, minGcp: g.minGcp, minQc: g.minQc,
        qcRatio: g.qcRatio, qcDensity: g.qcDensity };
      const r = planCorridor(L, c);
      return { kind, frame, L, zones: [], segs: r.segs, corridorPoints: r.points };
    }
    let P = normalize(rings.map(r => r.map(p => frame.fwd(p[0], p[1]))));
    if (!P.length) return { kind, frame, P, zones: [], segs: [], problem: 'not a valid polygon' };
    if (selfCrosses(P)) return { kind, frame, P, zones: [], segs: [], problem: 'outline crosses itself; fix the geometry first (e.g. QGIS Fix geometries)' };
    if (polyArea(P) < 1) return { kind, frame, P, zones: [], segs: [], problem: 'polygon has no area (under 1 m²)' };
    let reg = null;
    if (q.regular) {
      const A0 = polyArea(P), g = regularize(P, Math.max(5, +q.regTol || 50));
      if (g && g.P.length) {
        const added = polyArea(g.P) - A0;
        if (added <= 0.5 * A0) { P = g.P; reg = { added, how: g.how, of: A0 }; }
      }
    }
    const r = planPart(P, o);
    return { kind, frame, P, zones: r.zones, segs: r.segs, reg };
  }

  const SEG_KEYS = ['area', 'mode', 'maxLen', 'overlap', 'offcut', 'angleMode', 'angle', 'zones', 'align', 'regular', 'regTol'];
  const CORRIDOR_KEYS = ['maxLen', 'overlap', 'corridorWidth', 'gcpSpacing', 'bend', 'inset', 'shared', 'minGcp', 'minQc', 'qcRatio', 'qcDensity'];
  const safeName = s => String(s || '').replace(/[<>:"/\\|?*\x00-\x1f]+/g, '_').replace(/\s+/g, ' ').trim().slice(0, 100).replace(/[. ]+$/, '');
  const pad = (n, w) => String(n).padStart(w, '0');

  /* features: [{id, name, index, geom: 'polygon' | 'line', parts, include, angle (optional
     per-feature fixed azimuth)}]; q: params (DEFAULTS); pins: [{kind, lon, lat}];
     cache: a Map kept by the caller between runs; progress(done, total) optional. */
  function plan(features, q, pins = [], cache = new Map(), progress = null) {
    q = { ...DEFAULTS, ...q };
    const { g } = optionsOf(q);
    const warnings = [];
    const jobs = [];
    for (const f of features) {
      if (!f.include) continue;
      if (f.geom === 'polygon') f.parts.forEach((rings, pi) => jobs.push({ f, pi, kind: 'area', rings }));
      else if (f.geom === 'line') f.parts.forEach((line, pi) => jobs.push({ f, pi, kind: 'line', rings: line }));
    }
    const parts = [];
    jobs.forEach((j, n) => {
      const qq = j.f.angle != null && j.f.angle !== '' ? { ...q, angleMode: 'fixed', angle: +j.f.angle } : q;
      const keys = j.kind === 'line' ? CORRIDOR_KEYS : SEG_KEYS;
      const key = j.f.id + '|' + j.pi + '|' + j.kind + '|' + keys.map(k => qq[k]).join('|') + '|' + JSON.stringify(j.rings).length;
      let r = cache.get(key);
      if (!r) {
        try { r = segmentPart(j.kind === 'line' ? 'line' : 'area', j.rings, qq); } catch (e) { r = { problem: String(e && e.message || e), segs: [], zones: [] }; }
        cache.set(key, r);
      }
      parts.push({ ...j, r });
      if (progress) progress(n + 1, jobs.length);
    });
    if (cache.size > 400) { const keep = new Set(parts.map(p => p.r)); for (const [k, v] of cache) if (!keep.has(v)) cache.delete(k); }

    // control points per part, in the part frame
    const fp = flightParams(q);
    const segments = [], points = [], zones = [], regular = [];
    const groups = new Map();            // base name -> running number
    const usedPins = new Set();
    // where automatic points were moved from (kept clear), and automatic points removed ({kind: 'x', was})
    const supLL = pins.flatMap(p => p.kind !== 'x' && Array.isArray(p.from) ? [{ ll: [+p.from[0], +p.from[1]], kind: p.origKind || p.kind }] : []);
    const delLL = pins.filter(p => p.kind === 'x').map(p => ({ ll: [+p.lon, +p.lat], kind: p.was === 'gcp' || p.was === 'qc' ? p.was : null }));
    for (const pt of parts) {
      const { f, pi, r } = pt;
      if (r.problem) { warnings.push(`${f.name || 'Feature ' + f.index}: ${r.problem}`); continue; }
      const toLL = Q => Q.map(ring => ring.map(p => r.frame.inv(p[0], p[1])));
      const segBase = segments.length;
      if (r.reg) regular.push({ fid: f.id, part: pi, poly: toLL(r.P), added: r.reg.added, of: r.reg.of, how: r.reg.how });
      // a pin belongs to the part it actually falls inside (and to one part only); the places
      // automatic points were moved from stay clear, and removed ones go, in every part
      const sup = supLL.map(s => ({ p: r.frame.fwd(s.ll[0], s.ll[1]), kind: s.kind }));
      const del = delLL.map(d => ({ p: r.frame.fwd(d.ll[0], d.ll[1]), kind: d.kind }));
      const inFlyTol = (p, s) => inPoly(p, s.fly) || boundaryDist(p, s.fly) < 0.05;
      const pinsHere = test => {
        const mine = pins.filter(p => p.kind !== 'x' && !usedPins.has(p.id)).map(p => ({ kind: p.kind, p: r.frame.fwd(p.lon, p.lat), id: p.id })).filter(p => test(p));
        for (const p of mine) usedPins.add(p.id);
        return mine;
      };
      let ctl;
      if (r.kind === 'line') {
        const supR = Math.max(30, Math.min(120, 0.4 * Math.max(1, +q.corridorWidth)));
        const near = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) < supR;
        const removed = r.segs.map(() => ({ gcp: 0, qc: 0 })), pts = [];
        for (const x of r.corridorPoints) {
          if (sup.some(s => (!s.kind || s.kind === x.kind) && near(x.p, s.p))) continue;
          pts.push({ ...x });
        }
        // remove only the single nearest matching automatic point per deletion pin (matching placeControl)
        for (const d of del) {
          let bi = -1, bd = supR * supR;
          pts.forEach((k, j) => {
            if (!k.gone && (!d.kind || k.kind === d.kind)) {
              const qd = (k.p[0] - d.p[0]) ** 2 + (k.p[1] - d.p[1]) ** 2;
              if (qd < bd) { bd = qd; bi = j; }
            }
          });
          if (bi >= 0) { pts[bi].gone = true; for (const i of pts[bi].m) removed[i][pts[bi].kind]++; }
        }
        const kept = pts.filter(k => !k.gone);
        for (const p of pinsHere(x => r.segs.some(s => (x.kind === 'gcp' && g.shared) ? inFlyTol(x.p, s) : inPoly(x.p, s.core)))) {
          const m = r.segs.map((s, i) => ((p.kind === 'gcp' && g.shared) ? inFlyTol(p.p, s) : inPoly(p.p, s.core)) ? i : -1).filter(i => i >= 0);
          kept.push({ p: p.p, m: p.kind === 'qc' ? m.slice(0, 1) : m, kind: p.kind, pinned: p.id || true });
        }
        ctl = { points: kept, short: r.segs.map(() => 0), removed };
      } else ctl = placeControl(r.P, r.segs, g, pinsHere(x => r.segs.some(s => (x.kind === 'gcp' && g.shared) ? inFlyTol(x.p, s) : inPoly(x.p, s.core))), sup, del);
      const base = safeName(f.name) || 'AOI-' + f.index;
      r.zones.forEach((z, zi) => zones.push({ fid: f.id, part: pi, zone: zi, poly: toLL(z.poly), az: ((90 - z.ang * R2D) % 180 + 180) % 180, n: r.segs.filter(s => s.zone === zi).length }));
      r.segs.forEach((s, si) => {
        const num = (groups.get(base) || 0) + 1;
        groups.set(base, num);
        const corridor = r.kind === 'line';
        const est = corridor ? estimateCorridor(s.flyLine, q, fp, Math.max(1, +q.corridorWidth)) : estimateFlight(s.fly, q, fp);
        const mr = corridor ? null : minRect(s.core);
        const ext = corridor ? [s.len, Math.max(1, +q.corridorWidth)] : [mr.w, mr.h];   // a route piece: along × across
        segments.push({
          id: segBase + si, fid: f.id, part: pi, zone: s.zone || 0, kind: corridor ? 'corridor' : 'area', base, num,
          core: toLL(s.core), fly: toLL(s.fly), area: s.area, flyArea: s.flyArea,
          dims: [Math.max(...ext), Math.min(...ext)], cutAz: s.ang != null ? ((90 - s.ang * R2D) % 180 + 180) % 180 : null,
          line: corridor ? s.flyLine.map(p => r.frame.inv(p[0], p[1])) : null,
          est, gcp: 0, qc: 0, short: ctl.short[si] || 0, removed: (ctl.removed && ctl.removed[si]) || { gcp: 0, qc: 0 }, flags: [], station: '',
        });
      });
      for (const c of ctl.points) {
        const [lon, lat] = r.frame.inv(c.p[0], c.p[1]);
        points.push({ kind: c.kind, lon, lat, segs: c.m.map(i => segBase + i), pinned: !!c.pinned, pin: typeof c.pinned === 'string' ? c.pinned : null });
      }
    }
    // names: segments "<base>-NN" (keep already-numbered single-segment inputs like "AOI-1-01" as-is)
    const width = new Map();
    for (const s of segments) width.set(s.base, Math.max(width.get(s.base) || 2, String(groups.get(s.base)).length));
    for (const s of segments) s.name = groups.get(s.base) === 1 && /-\d+$/.test(s.base) ? s.base : `${s.base}-${pad(s.num, width.get(s.base))}`;
    const firstSeg = p => p.segs.length ? Math.min(...p.segs) : 1e9;
    const segCtr = segments.map(s => centroidLL(s.core));
    const order = (a, b) => firstSeg(a) - firstSeg(b) || angleAround(a, segCtr[firstSeg(a)]) - angleAround(b, segCtr[firstSeg(b)]);
    const gcps = points.filter(p => p.kind === 'gcp').sort(order), qcs = points.filter(p => p.kind === 'qc').sort(order);
    const wg = Math.max(2, String(gcps.length).length), wq = Math.max(2, String(qcs.length).length);
    gcps.forEach((p, i) => { p.name = 'GCP-' + pad(i + 1, wg); });
    qcs.forEach((p, i) => { p.name = 'QC-' + pad(i + 1, wq); });
    const all = gcps.concat(qcs);
    for (const p of all) for (const i of p.segs) { if (p.kind === 'gcp') segments[i].gcp++; else segments[i].qc++; }

    // base stations over all segments, in one frame for the whole plan
    let bases = [];
    if (q.bases && segments.length) {
      let lo0 = Infinity, lo1 = -Infinity, la0 = Infinity, la1 = -Infinity;
      for (const s of segments) for (const p of s.fly[0]) { lo0 = Math.min(lo0, p[0]); lo1 = Math.max(lo1, p[0]); la0 = Math.min(la0, p[1]); la1 = Math.max(la1, p[1]); }
      const fr = localFrame((lo0 + lo1) / 2, (la0 + la1) / 2);
      const segPts = segments.map(s => s.fly[0].map(p => fr.fwd(p[0], p[1])));
      const range = Math.max(0.1, +q.baseRange) * 1000;
      bases = placeBases(segPts, range).map(b => { const [lon, lat] = fr.inv(b.p[0], b.p[1]); return { kind: 'base', lon, lat, radius: b.r, range, segs: b.segs, over: b.over }; });
      bases.sort((a, b) => Math.min(...a.segs) - Math.min(...b.segs));
      bases.forEach((b, i) => { b.name = 'D-RTK-' + pad(i + 1, 2); for (const si of b.segs) segments[si].station = b.name; });
      for (const b of bases) if (b.over) warnings.push(`${b.name}: one segment is larger than the base range (${(range / 1000).toFixed(1)} km).`);
    }
    // checks per segment
    const T = +q.area * 1e6;
    for (const s of segments) {
      const minG = s.kind === 'corridor' ? +q.minGcp : gcpNeed(s.area, g);
      const rm = s.removed;          // fewer points because the user removed some: their call, a warning only
      if (s.gcp < minG) s.flags.push(rm.gcp ? ['warn', `${s.gcp} of ${minG} GCPs: ${rm.gcp} removed by hand`] : ['err', `${s.gcp} of ${minG} GCPs: no room inside the inset`]);
      if (s.qc < +q.minQc) s.flags.push(rm.qc ? ['warn', `${s.qc} of ${q.minQc} QC points: ${rm.qc} removed by hand`] : ['err', `${s.qc} of ${q.minQc} QC points`]);
      if (s.dims[0] > +q.maxLen * 1.001 + (s.kind === 'corridor' ? 1 : 0)) s.flags.push(['warn', `longer than ${q.maxLen} m (${Math.round(s.dims[0])} m)`]);
      if (s.kind === 'area' && q.mode === 'min' && s.area < T * 0.999) s.flags.push(['info', 'smaller than the minimum area (a whole small part, an offcut that could not join a neighbour, or half of a block that was longer than the longest side)']);
      if (s.kind === 'area' && q.mode === 'max' && s.area > T * 1.001) s.flags.push(['warn', 'larger than the maximum area']);
    }
    const sum = (a, f) => a.reduce((s, x) => s + f(x), 0);
    const stats = {
      segments: segments.length, area: sum(segments, s => s.area), flyArea: sum(segments, s => s.flyArea),
      gcp: gcps.length, qc: qcs.length, bases: bases.length, minutes: sum(segments, s => s.est.minutes),
      flagged: segments.filter(s => s.flags.some(f => f[0] === 'err' || f[0] === 'warn')).length,
      sharedGcp: gcps.filter(p => p.segs.length > 1).length, gsd: fp.gsd, lineSpacing: fp.lineSp, speed: fp.speed,
      areas: features.filter(f => f.include && f.geom === 'polygon').length, routes: features.filter(f => f.include && f.geom === 'line').length,
      regAdded: sum(regular, x => x.added),
    };
    const unused = pins.filter(p => p.kind !== 'x' && !usedPins.has(p.id));
    if (unused.length) warnings.push(`${unused.length} moved or added point${unused.length > 1 ? 's are' : ' is'} outside every included area and ${unused.length > 1 ? 'were' : 'was'} left out.`);
    return { segments, points: all, bases, zones, regular, stats, warnings, params: q, unusedPins: unused.map(p => p.id) };
  }

  /* The planned flight lines of one flight polygon (lon/lat rings), for drawing: parallel lines
     along the long axis at the line spacing, clipped to the polygon. Returns [[[lon, lat], [lon, lat]], ...]. */
  function flightLines(flyLL, q) {
    q = { ...DEFAULTS, ...q };
    const fp = flightParams(q);
    const fr = partFrame(flyLL);
    const Q = flyLL.map(r => r.map(p => fr.fwd(p[0], p[1])));
    const mr = minRect(Q);
    const ang = mr.w >= mr.h ? mr.ang : mr.ang + Math.PI / 2;
    const R = rotatePoly(Q, ang), b = bbox(R), V = b[3] - b[1];
    const nl = Math.max(1, Math.ceil(V / fp.lineSp - 1e-9));
    const out = [];
    for (let j = 0; j < nl; j++) {
      const v = b[1] + V * (j + 0.5) / nl;
      const xs = [];
      for (const ring of R) for (let i = 0, n = ring.length, k = n - 1; i < n; k = i++) {
        const a = ring[k], c = ring[i];
        if ((a[1] > v) !== (c[1] > v)) xs.push(a[0] + (v - a[1]) * (c[0] - a[0]) / (c[1] - a[1]));
      }
      if (xs.length < 2) continue;
      const u0 = Math.min(...xs), u1 = Math.max(...xs);
      const ends = j % 2 ? [u1, u0] : [u0, u1];
      out.push(ends.map(u => { const p = unrotatePt([u, v], ang); return fr.inv(p[0], p[1]); }));
    }
    return out;
  }
  function centroidLL(Q) { const r = Q[0]; let x = 0, y = 0; for (const p of r) { x += p[0]; y += p[1]; } return [x / r.length, y / r.length]; }
  function angleAround(p, c) { return c ? (Math.atan2(p.lon - c[0], p.lat - c[1]) + 2 * Math.PI) % (2 * Math.PI) : 0; }

  /* Project one camera station's 4 corners onto flat ground (or groundZ) -> {id, lon, lat, agl, gsd, ring}. */
  function stationFootprint(st, cam, groundZ = 0, frame = null) {
    const w = Math.max(0.1, +cam.w || 35.9), h = Math.max(0.1, +cam.h || 24.0);
    const f = Math.max(0.1, +cam.f || 35.0), px = Math.max(1, +cam.px || 8192);
    const zCam = st.z != null ? +st.z : (+st.alt || 100);
    const agl = Math.max(1, zCam - groundZ);
    const gsd = agl * w / px / f * 100;
    const pRad = Math.max(-60, Math.min(60, +st.pitch || 0)) * D2R;
    const rRad = Math.max(-60, Math.min(60, +st.roll || 0)) * D2R;
    const yRad = (+st.yaw || 0) * D2R;
    const cr = Math.cos(rRad), sr = Math.sin(rRad), cp = Math.cos(pRad), sp = Math.sin(pRad), cy = Math.cos(yRad), sy = Math.sin(yRad);
    const fr = frame || localFrame(st.lon, st.lat);
    const [sx, sy0] = frame ? fr.fwd(st.lon, st.lat) : [0, 0];
    const corners = [[-w / 2, h / 2], [w / 2, h / 2], [w / 2, -h / 2], [-w / 2, -h / 2]];
    const ring = corners.map(([cx, cy0]) => {
      const x1 = cx * cr - f * sr, y1 = cy0, z1 = -cx * sr - f * cr;
      const x2 = x1, y2 = y1 * cp - z1 * sp, z2 = y1 * sp + z1 * cp;
      const rx = x2 * cy + y2 * sy, ry = -x2 * sy + y2 * cy, rz = Math.min(-1e-3, z2);
      const t = agl / (-rz);
      return fr.inv(sx + rx * t, sy0 + ry * t);
    });
    return { id: st.id || '', segment: st.segment || '', lon: st.lon, lat: st.lat, agl, gsd, ring };
  }

  function cameraFootprints(planObj, q) {
    if (!planObj || !planObj.segments || !planObj.segments.length) return [];
    q = { ...DEFAULTS, ...(q || {}) };
    const fp = flightParams(q);
    const halfAcross = fp.across * 0.5, halfAlong = fp.along * 0.5;
    const agl = Math.max(1, +q.alt || 100);
    const out = [];
    let seq = 1;
    for (const s of planObj.segments) {
      const lines = (s.kind === 'corridor' && s.line) ? corridorLines(s.line, Math.max(1, +q.corridorWidth || 100), q) : flightLines(s.fly, q);
      if (!lines.length) continue;
      const fr = localFrame(lines[0][0][0], lines[0][0][1]);
      for (const ln of lines) {
        if (ln.length < 2) continue;
        const loc = ln.map(p => fr.fwd(p[0], p[1]));
        const cum = [0];
        for (let i = 1; i < loc.length; i++) cum.push(cum[i - 1] + Math.hypot(loc[i][0] - loc[i - 1][0], loc[i][1] - loc[i - 1][1]));
        const total = cum[cum.length - 1];
        if (total < 0.1) continue;
        const nShots = Math.max(2, Math.floor(total / fp.shotSp + 1e-9) + 1);
        const step = total / Math.max(1, nShots - 1);
        for (let sh = 0; sh < nShots; sh++) {
          const dist = Math.min(total, sh * step);
          let k = 0;
          while (k < cum.length - 2 && cum[k + 1] < dist) k++;
          const dx = loc[k + 1][0] - loc[k][0], dy = loc[k + 1][1] - loc[k][1];
          const segL = Math.max(1e-9, cum[k + 1] - cum[k]), t = Math.max(0, Math.min(1, (dist - cum[k]) / segL));
          const x = loc[k][0] + t * dx, y = loc[k][1] + t * dy;
          const dLen = Math.hypot(dx, dy) || 1, ux = dx / dLen, uy = dy / dLen;
          // Right vector (rx, ry) = (uy, -ux), forward vector = (ux, uy)
          const rx = uy * halfAcross, ry = -ux * halfAcross, fx = ux * halfAlong, fy = uy * halfAlong;
          const [lon, lat] = fr.inv(x, y);
          const ring = [
            fr.inv(x - rx + fx, y - ry + fy),
            fr.inv(x + rx + fx, y + ry + fy),
            fr.inv(x + rx - fx, y + ry - fy),
            fr.inv(x - rx - fx, y - ry - fy),
          ];
          out.push({ id: `SIM-${seq++}`, segment: s.name, segId: s.id, lon, lat, agl, gsd: fp.gsd, ring });
        }
      }
    }
    return out;
  }

  function parseEoCsv(text, crsObj = null, defaultAlt = 100, groundZ = 0) {
    const lines = String(text || '').split(/\r?\n/).map(l => l.trim()).filter(l => l && !l.startsWith('#'));
    if (lines.length < 2) return { stations: [], warnings: ['EO file needs header + data rows.'] };
    const delim = lines[0].includes('\t') ? '\t' : (lines[0].includes(';') ? ';' : ',');
    const split = ln => ln.split(delim).map(c => c.trim().replace(/^"|"$/g, ''));
    const hdr = split(lines[0]).map(h => h.toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_|_$/g, ''));
    const findCol = names => hdr.findIndex(h => names.includes(h) || names.some(a => h.startsWith(a + '_') || h.endsWith('_' + a)));
    const iId = findCol(['image', 'photo', 'filename', 'file', 'name', 'id', 'station']);
    const iLat = findCol(['lat', 'latitude', 'y_lat']);
    const iLon = findCol(['lon', 'lng', 'long', 'longitude', 'x_lon']);
    const iE = findCol(['easting', 'east', 'x', 'e']);
    const iN = findCol(['northing', 'north', 'y', 'n']);
    const iAlt = findCol(['alt', 'altitude', 'z', 'height', 'elev', 'elevation', 'agl']);
    const iYaw = findCol(['yaw', 'kappa', 'heading', 'azimuth', 'az', 'course']);
    const iPitch = findCol(['pitch', 'phi', 'tilt']);
    const iRoll = findCol(['roll', 'omega', 'bank']);
    const hasLL = iLat >= 0 && iLon >= 0, hasEN = iE >= 0 && iN >= 0;
    if (!hasLL && !hasEN) return { stations: [], warnings: ['No Lat/Lon or Easting/Northing columns found.'] };

    const stations = [], pitches = [];
    for (let r = 1; r < lines.length; r++) {
      const cols = split(lines[r]);
      let lon, lat;
      if (hasLL && (!crsObj || !hasEN)) { lat = +cols[iLat]; lon = +cols[iLon]; }
      else if (hasEN && crsObj) { [lon, lat] = crsObj.inv(+cols[iE], +cols[iN]); }
      else continue;
      if (!Number.isFinite(lon) || !Number.isFinite(lat) || Math.abs(lon) > 180 || Math.abs(lat) > 90) continue;
      const alt = iAlt >= 0 && cols[iAlt] !== '' && Number.isFinite(+cols[iAlt]) ? +cols[iAlt] : (defaultAlt + groundZ);
      const yaw = iYaw >= 0 && cols[iYaw] !== '' && Number.isFinite(+cols[iYaw]) ? +cols[iYaw] : null;
      const pitch = iPitch >= 0 && cols[iPitch] !== '' && Number.isFinite(+cols[iPitch]) ? +cols[iPitch] : 0;
      const roll = iRoll >= 0 && cols[iRoll] !== '' && Number.isFinite(+cols[iRoll]) ? +cols[iRoll] : 0;
      pitches.push(pitch);
      stations.push({ id: iId >= 0 ? cols[iId] : `EO-${r}`, segment: 'EO', lon, lat, z: alt, yaw, pitch, roll });
    }
    if (!stations.length) return { stations: [], warnings: ['No valid EO rows found.'] };
    const medP = [...pitches].sort((a, b) => a - b)[Math.floor(pitches.length / 2)];
    if (medP < -45) for (const s of stations) s.pitch += 90;
    else if (medP > 45) for (const s of stations) s.pitch -= 90;
    if (stations.some(s => s.yaw == null)) {
      const fr = localFrame(stations[0].lon, stations[0].lat);
      const locs = stations.map(s => fr.fwd(s.lon, s.lat));
      for (let i = 0; i < stations.length; i++) {
        if (stations[i].yaw != null) continue;
        const k = i + 1 < locs.length ? i : Math.max(0, i - 1);
        const m = i + 1 < locs.length ? i + 1 : i;
        stations[i].yaw = (Math.atan2(locs[m][0] - locs[k][0], locs[m][1] - locs[k][1]) * R2D + 360) % 360;
      }
    }
    return { stations, warnings: [] };
  }

  function overlapGrid(footprints, cellM = 0) {
    if (!footprints || !footprints.length) return null;
    const meanLon = footprints.reduce((a, f) => a + f.lon, 0) / footprints.length;
    const meanLat = footprints.reduce((a, f) => a + f.lat, 0) / footprints.length;
    const fr = localFrame(meanLon, meanLat);
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    const quads = footprints.map(fp => fp.ring.map(p => {
      const xy = fr.fwd(p[0], p[1]);
      if (xy[0] < x0) x0 = xy[0]; if (xy[0] > x1) x1 = xy[0];
      if (xy[1] < y0) y0 = xy[1]; if (xy[1] > y1) y1 = xy[1];
      return xy;
    }));
    const span = Math.max(10, x1 - x0, y1 - y0);
    let cell = cellM > 0 ? cellM : Math.max(3, Math.min(50, Math.round(span / 120)));
    while (span / cell > 350) cell *= 1.5;
    const width = Math.max(1, Math.ceil((x1 - x0) / cell));
    const height = Math.max(1, Math.ceil((y1 - y0) / cell));
    const counts = new Uint16Array(width * height);
    const inQ = (x, y, q) => {
      let pos = false, neg = false;
      for (let i = 0; i < 4; i++) {
        const a = q[i], b = q[(i + 1) % 4];
        const c = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
        if (c > 0) pos = true; else if (c < 0) neg = true;
        if (pos && neg) return false;
      }
      return true;
    };
    for (const q of quads) {
      const c0 = Math.max(0, Math.floor((Math.min(q[0][0], q[1][0], q[2][0], q[3][0]) - x0) / cell));
      const c1 = Math.min(width - 1, Math.floor((Math.max(q[0][0], q[1][0], q[2][0], q[3][0]) - x0) / cell));
      const r0 = Math.max(0, Math.floor((y1 - Math.max(q[0][1], q[1][1], q[2][1], q[3][1])) / cell));
      const r1 = Math.min(height - 1, Math.floor((y1 - Math.min(q[0][1], q[1][1], q[2][1], q[3][1])) / cell));
      for (let r = r0; r <= r1; r++) {
        const cy = y1 - (r + 0.5) * cell, off = r * width;
        for (let c = c0; c <= c1; c++) if (inQ(x0 + (c + 0.5) * cell, cy, q)) counts[off + c]++;
      }
    }
    const vals = [];
    for (let i = 0; i < counts.length; i++) if (counts[i] > 0) vals.push(counts[i]);
    const n = Math.max(1, vals.length);
    const gsdVals = footprints.map(f => f.gsd);
    const [lon0, lat1] = fr.inv(x0, y1), [lon1, lat0] = fr.inv(x0 + width * cell, y1 - height * cell);
    return {
      width, height, cellM: cell, lon0, lat0, lon1, lat1, counts,
      stats: {
        stations: footprints.length,
        meanOverlap: vals.length ? vals.reduce((a, b) => a + b, 0) / n : 0,
        pctGe5: vals.length ? 100 * vals.filter(v => v >= 5).length / n : 0,
        gsdMean: gsdVals.reduce((a, b) => a + b, 0) / Math.max(1, gsdVals.length),
      },
    };
  }

  return {
    // geodesy
    WGS84, GRS80, CLARKE80, TM, utmZone, outputCrs, recommendCrs, localFrame, wgs84ToPsd93, psd93ToWgs84,
    // planning & overlap
    plan, DEFAULTS, CAMERAS, optionsOf, segmentPart, planPart, zonesOf, placeControl, placeBases, flightParams, estimateFlight, flightLines, estimateCorridor, corridorLines,
    stationFootprint, cameraFootprints, parseEoCsv, overlapGrid,
    planCorridor, bufferLine, lineLength, pushChords, chordSplit, commonEdges, sharedSites,
    // segmentation
    segmentZone, bestSegmentation, costOf, COUNT,
    // geometry
    ringArea, polyArea, multiArea, normalize, bbox, bboxMulti, inRing, inPoly, boundaryDist, sdist, centroid, interiorPoint,
    rotatePoly, unrotatePoly, unrotatePt, hull, minRect, extentAt,
    regularize, simplifyOut, splitAxis, areaBelow, cutAtArea, dissolve, clipToRects, sharedLength, simplifyRing, mergeIntervals,
  };
});
