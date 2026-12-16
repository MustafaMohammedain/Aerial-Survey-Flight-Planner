// The planning engine (flightplanner/web/engine.js) on the sample area and on synthetic shapes.
// Run: node --test tests/      (needs Python on PATH to read the sample KMZ with flightplanner.readers)
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import { existsSync } from 'node:fs';

const require = createRequire(import.meta.url);
const ROOT = join(dirname(fileURLToPath(import.meta.url)), '..');
const E = require(join(ROOT, 'flightplanner', 'web', 'engine.js'));
const SAMPLE = join(ROOT, 'Guide & Sample', 'Topo_Requested_Area.kmz');

function readSample() {
  if (!existsSync(SAMPLE)) return null;
  const code = 'import sys, json; sys.path.insert(0, sys.argv[1]); from flightplanner import readers; ' +
    'print(json.dumps(readers.to_json(readers.read_path(sys.argv[2]))))';
  const out = execFileSync('python', ['-I', '-B', '-c', code, ROOT, SAMPLE], { encoding: 'utf8', maxBuffer: 64 << 20 });
  return JSON.parse(out)[0].features.map(f => ({ ...f, id: 'f' + f.index, include: true }));
}
const FEATURES = readSample();
const needSample = FEATURES ? {} : { skip: 'optional local sample KMZ not present' };

// The tests below were written for these settings (the defaults until 2026-11-18); the current
// defaults have a test of their own at the end.
const BASE = { area: 1, mode: 'min', overlap: 15, regTol: 50, qcRatio: 3, qcDensity: 0, inset: 30, sharedPerEdge: 2, gcpApart: 250 };
const DEF = { ...E.DEFAULTS, ...BASE };
const plan = (f, q = {}, ...rest) => E.plan(f, { ...BASE, ...q }, ...rest);

/* Checks every plan must pass, in each part's own metric frame:
   the segment cores tile the area exactly, each core lies in its flight polygon, flight polygons stay in the
   area, the overlap reaches exactly half its width across every cut, and control points keep their rules. */
function invariants(P, feats, q) {
  q = { ...DEF, ...q };
  const fails = [];
  const fail = (...a) => fails.push(a.join(' '));
  const half = q.overlap / 2;
  for (const f of feats) {
    const segs = P.segments.filter(s => s.fid === f.id);
    if (!segs.length) continue;
    const fr = E.localFrame(f.parts[0][0][0][0], f.parts[0][0][0][1]);
    const AOI = E.normalize(f.parts[0].map(r => r.map(p => fr.fwd(...p))));
    const cores = segs.map(s => E.normalize(s.core.map(r => r.map(p => fr.fwd(...p)))));
    const flys = segs.map(s => E.normalize(s.fly.map(r => r.map(p => fr.fwd(...p)))));
    const A = E.polyArea(AOI), sum = cores.reduce((t, c) => t + E.polyArea(c), 0);
    if (Math.abs(A - sum) > 2e-8 * A + 1e-6) fail(f.name, 'area', A, sum);
    segs.forEach((s, i) => {
      for (const r of cores[i]) for (const p of r) if (!E.inPoly(p, flys[i]) && E.boundaryDist(p, flys[i]) > 1e-3) fail(s.name, 'core outside flight polygon');
      for (const r of flys[i]) for (const p of r) if (!E.inPoly(p, AOI) && E.boundaryDist(p, AOI) > 0.05) fail(s.name, 'flight polygon outside the area by', E.boundaryDist(p, AOI));
      for (const r of cores[i]) for (let k = 0; k < r.length; k++) {
        const a = r[k], b = r[(k + 1) % r.length], L = Math.hypot(b[0] - a[0], b[1] - a[1]);
        if (L < 3 * half + 2) continue;
        const m = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
        if (E.boundaryDist(m, AOI) < 0.5) continue;                 // the area's own edge, not a cut
        const nx = (b[1] - a[1]) / L, ny = -(b[0] - a[0]) / L;
        const probe = [m[0] + nx * (half - 0.2), m[1] + ny * (half - 0.2)];
        if (!E.inPoly(probe, AOI)) continue;
        if (!E.inPoly(probe, flys[i])) fail(s.name, 'overlap does not reach across a cut');
        const beyond = [m[0] + nx * (half + 1.5), m[1] + ny * (half + 1.5)];
        if (E.inPoly(beyond, flys[i]) && E.boundaryDist(beyond, flys[i]) > 0.5) fail(s.name, 'overlap reaches too far');
      }
    });
    for (const p of P.points.filter(p => p.segs.some(i => segs.some(s => s.id === i)))) {
      const x = fr.fwd(p.lon, p.lat);
      if (!E.inPoly(x, AOI)) fail(p.name, 'outside the area');
      else {
        // the inset, or in a narrow block 15 % of its width
        const ks = p.segs.map(si => segs.findIndex(s => s.id === si)).filter(k => k >= 0);
        const inset = Math.min(q.inset, Math.max(0, ...ks.map(k => { const r = E.minRect(cores[k]); return 0.15 * Math.min(r.w, r.h); })));
        if (E.boundaryDist(x, AOI) < inset - 0.5) fail(p.name, 'closer to the edge than the inset');
      }
      for (const si of p.segs) {
        const k = segs.findIndex(s => s.id === si);
        if (q.shared && !E.inPoly(x, flys[k]) && E.boundaryDist(x, flys[k]) > 0.1) fail(p.name, 'not in the flight polygon of', segs[k].name);
        if (!q.shared && p.segs.length > 1) fail(p.name, 'shared although sharing is off');
      }
    }
  }
  return fails;
}

test('geodesy: WGS 84 to PSD93 / UTM 40N matches the Python converter', () => {
  const [E1, N1] = E.outputCrs('psd93-utm40').fwd(56.3, 22.23);
  assert.ok(Math.abs(E1 - 427571.8686) < 2e-3, String(E1));
  assert.ok(Math.abs(N1 - 2458208.8129) < 2e-3, String(N1));
  const [lon, lat] = E.psd93ToWgs84(...E.wgs84ToPsd93(56.3, 22.23));
  assert.ok(Math.abs(lon - 56.3) < 1e-8 && Math.abs(lat - 22.23) < 1e-8);     // 1 mm: the height is not carried
});

for (const [label, q] of [
  ['defaults (1 km² minimum, shared GCPs)', {}],
  ['own GCPs per segment', { shared: false }],
  ['target size, 30 m overlap', { mode: 'target', overlap: 30, area: 0.6 }],
  ['maximum size, fixed 45° cuts, no zones', { mode: 'max', area: 0.5, angleMode: 'fixed', angle: 45, zones: false }],
]) {
  test(`sample plan: ${label}`, needSample, () => {
    const P = plan(FEATURES, q);
    assert.ok(P.segments.length > 0);
    assert.deepEqual(invariants(P, FEATURES, q), []);
    const Q = { ...DEF, ...q }, T = Q.area * 1e6;
    for (const s of P.segments) {
      assert.ok(s.gcp >= Q.minGcp, `${s.name}: ${s.gcp} GCPs`);
      assert.ok(s.qc >= Q.minQc, `${s.name}: ${s.qc} QC`);
      assert.ok(s.dims[0] <= Q.maxLen * 1.001, `${s.name}: ${s.dims[0]} m long`);
      if (Q.mode === 'max') assert.ok(s.area <= T * 1.001, `${s.name}: ${s.area} m² over the maximum`);
    }
    if (Q.mode === 'min') {                       // under the minimum: a whole small part, or half of a block that was too long
      const small = P.segments.filter(s => s.area < T * 0.999);
      for (const s of small) assert.ok(P.segments.filter(x => x.fid === s.fid && x.part === s.part).length === 1 || s.area >= T / 2 - 1, `${s.name} is an offcut`);
    }
  });
}

test('sample plan: names, numbering and the bent parts get zones', needSample, () => {
  const P = plan(FEATURES, {});
  const names = P.segments.map(s => s.name);
  assert.equal(new Set(names).size, names.length);
  assert.ok(names.includes('YKC_LOC_1-01'));
  const pts = P.points.map(p => p.name);
  assert.equal(new Set(pts).size, pts.length);
  assert.match(pts[0], /^GCP-\d{3}$/);
  const zoned = new Set(P.zones.filter(z => z.zone > 0).map(z => z.fid));
  assert.ok(zoned.has('f33'), 'the bent part (feature 33) is split into zones');
  assert.equal(P.stats.flagged, 0, 'no segment breaks the size, length or GCP rules');
  // zones only when they pay: feature 33 with zones beats its best single direction
  const f33 = FEATURES.filter(f => f.index === 33);
  const withZones = plan(f33, {}), without = plan(f33, { zones: false });
  assert.ok(Math.max(...withZones.segments.map(s => s.dims[0])) < Math.max(...without.segments.map(s => s.dims[0])));
  assert.ok(P.stats.sharedGcp > 0);
  assert.ok(P.bases.every(b => !b.over));
});

test('shared GCPs need fewer points than own points per segment', needSample, () => {
  const a = plan(FEATURES, { shared: true }), b = plan(FEATURES, { shared: false });
  assert.ok(a.stats.gcp < b.stats.gcp, `${a.stats.gcp} vs ${b.stats.gcp}`);
});

test('the cache: a control-point change re-uses the segmentation', needSample, () => {
  const cache = new Map();
  const a = plan(FEATURES, {}, [], cache);
  const n = cache.size;
  const b = plan(FEATURES, { density: 4 }, [], cache);
  assert.equal(cache.size, n);
  assert.deepEqual(a.segments.map(s => s.area), b.segments.map(s => s.area));
  assert.ok(b.stats.gcp >= a.stats.gcp);
});

test('points placed by hand: used inside an area, reported outside', needSample, () => {
  const P = plan(FEATURES, {});
  const g = P.points.find(p => p.kind === 'gcp' && p.segs.length === 1);
  const pins = [{ id: 'a', kind: 'gcp', lon: g.lon + 0.0002, lat: g.lat }, { id: 'b', kind: 'qc', lon: 10, lat: 10 }];
  for (const shared of [true, false]) {
    const Q = plan(FEATURES, { shared }, pins);
    const used = Q.points.filter(p => p.pinned);
    assert.equal(used.length, 1);
    assert.equal(used[0].pin, 'a');
    assert.deepEqual(Q.unusedPins, ['b']);
  }
});

test('GCP layout: points on every common edge, as many as asked', needSample, () => {
  for (const [perEdge, gcpApart] of [[1, 0], [2, 0], [3, 0], [2, 250]]) {
    const P = plan(FEATURES, { sharedPerEdge: perEdge, gcpApart });
    for (const f of FEATURES) {
      const segs = P.segments.filter(s => s.fid === f.id);
      if (segs.length < 2) continue;
      const fr = E.localFrame(...f.parts[0][0][0]);
      const cores = segs.map(s => E.normalize(s.core.map(r => r.map(p => fr.fwd(...p)))));
      for (let i = 0; i < segs.length; i++) for (let j = i + 1; j < segs.length; j++) {
        const L = E.commonEdges(cores[i], cores[j]).reduce((t, C) => t + E.lineLength(C), 0);
        if (L < (gcpApart ? 2 * gcpApart : 300)) continue;      // with the spacing, a short edge next to a close corner may hold one
        const both = P.points.filter(p => p.kind === 'gcp' && p.segs.includes(segs[i].id) && p.segs.includes(segs[j].id)).length;
        assert.ok(both >= perEdge, `${segs[i].name} / ${segs[j].name}: ${both} shared over ${Math.round(L)} m, ${perEdge} asked`);
      }
    }
  }
  const none = plan(FEATURES, { sharedPerEdge: 0 }), two = plan(FEATURES, {});
  assert.ok(none.stats.sharedGcp < two.stats.sharedGcp);
});

test('GCP spacing: block corners a short way apart share one point; cuts line up where the size allows', needSample, () => {
  const P = plan(FEATURES, {});
  const fr = E.localFrame(57, 23);
  const area = P.points.filter(p => p.kind === 'gcp' && p.segs.every(i => P.segments[i].kind === 'area'));
  const xy = area.map(p => fr.fwd(p.lon, p.lat));
  for (let i = 0; i < xy.length; i++) for (let j = i + 1; j < xy.length; j++) {
    const d = Math.hypot(xy[i][0] - xy[j][0], xy[i][1] - xy[j][1]);
    if (d >= DEF.gcpApart) continue;
    // only a small block's own points may stand closer (there is no room for more)
    const own = area[i].segs.length === 1 && area[j].segs.length === 1 && area[i].segs[0] === area[j].segs[0];
    assert.ok(own, `${area[i].name} and ${area[j].name} ${Math.round(d)} m apart`);
  }
  const close = Q => { const g = Q.points.filter(p => p.kind === 'gcp' && p.segs.length > 1).map(p => fr.fwd(p.lon, p.lat)); let n = 0;      // shared corners
    for (let i = 0; i < g.length; i++) for (let j = i + 1; j < g.length; j++) if (Math.hypot(g[i][0] - g[j][0], g[i][1] - g[j][1]) < 120) n++; return n; };
  assert.ok(close(plan(FEATURES, { gcpApart: 0, align: false })) > 5, 'without the spacing, staggered corners crowd');
  assert.equal(close(P), 0);
  // a trapezoid: equal cells stagger the cuts of its strips; lined up, corners serve four blocks
  const lf = E.localFrame(57, 22);
  const trap = [{ id: 't', index: 0, name: 't', geom: 'polygon', include: true, parts: [[[[0, 0], [5000, 0], [4300, 3000], [800, 3000]].map(p => lf.inv(p[0], p[1]))]] }];
  const plain = plan(trap, { align: false }), lined = plan(trap, {});
  const four = Q => Q.points.filter(p => p.kind === 'gcp' && p.segs.length === 4).length;
  assert.equal(four(plain), 0);
  assert.ok(four(lined) >= 3, `${four(lined)} crossings`);
  assert.ok(lined.stats.gcp < plain.stats.gcp, `${lined.stats.gcp} vs ${plain.stats.gcp}`);
  assert.equal(lined.segments.length, plain.segments.length);
  for (const s of lined.segments) assert.ok(s.area >= 1e6 * 0.999, `${s.name} ${s.area}`);      // min mode: still at least the size
});

test('GCP layout: every block framed by its GCPs, QC points inside the gaps', needSample, () => {
  for (const shared of [true, false]) {
    const P = plan(FEATURES, { shared });
    for (const s of P.segments) {
      const fr = E.localFrame(...s.core[0][0]);
      const core = E.normalize(s.core.map(r => r.map(p => fr.fwd(...p))));
      const G = P.points.filter(p => p.kind === 'gcp' && p.segs.includes(s.id)).map(p => fr.fwd(p.lon, p.lat));
      const Q = P.points.filter(p => p.kind === 'qc' && p.segs.includes(s.id)).map(p => fr.fwd(p.lon, p.lat));
      const mr = E.minRect(core), W = Math.min(mr.w, mr.h), H = E.hull(G);
      // no corner of the block far outside the hull of its GCPs (no open side)
      for (const p of core[0]) if (!E.inRing(p, H)) assert.ok(E.boundaryDist(p, [H]) <= 0.6 * W + 1, `${s.name}: a corner ${Math.round(E.boundaryDist(p, [H]))} m outside its GCPs (width ${Math.round(W)} m)`);
      // one QC for about every three GCPs, each well inside and nearer the middle of a gap than any GCP
      assert.equal(Q.length, Math.max(1, Math.round(G.length / 3)), `${s.name}: ${Q.length} QC for ${G.length} GCPs`);
      for (const x of Q) {
        const dg = Math.min(...G.map(g => Math.hypot(g[0] - x[0], g[1] - x[1])));
        assert.ok(E.boundaryDist(x, core) >= 30 - 0.5, `${s.name}: QC near the edge`);
        assert.ok(dg > 0.2 * W, `${s.name}: QC ${Math.round(dg)} m from a GCP`);
      }
    }
  }
});

test('GCP layout: a long block gets both ends and its middle, a compact one a broad triangle', () => {
  const fr = E.localFrame(57, 22);
  const ll = r => [r.map(p => fr.inv(p[0], p[1]))];
  const feat = (name, ring) => ({ id: name, index: 0, name, geom: 'polygon', parts: [ll(ring)], include: true });
  const along = (P, ax) => P.points.filter(p => p.kind === 'gcp').map(p => fr.fwd(p.lon, p.lat)[ax]).sort((a, b) => a - b);
  const long = plan([feat('long', [[0, 0], [900, 0], [900, 300], [0, 300]])], { area: 1 });
  const u = along(long, 0);
  assert.equal(u.length, 3);
  assert.ok(u[0] < 150 && u[2] > 750 && Math.abs(u[1] - 450) < 120, `long block GCPs at ${u.map(Math.round)}`);
  const qx = long.points.filter(p => p.kind === 'qc').map(p => fr.fwd(p.lon, p.lat)[0]);
  assert.ok(qx.every(x => x > 150 && x < 750), 'QC between the GCPs');
  const sq = plan([feat('square', [[0, 0], [600, 0], [600, 450], [0, 450]])], { area: 1 });
  const G = sq.points.filter(p => p.kind === 'gcp').map(p => fr.fwd(p.lon, p.lat));
  const tri = Math.abs(E.ringArea(E.hull(G)));
  assert.equal(G.length, 3);
  assert.ok(tri > 0.18 * 600 * 450, `triangle covers ${(tri / 270000).toFixed(2)} of the block`);
  const qc = sq.points.find(p => p.kind === 'qc'), c = fr.fwd(qc.lon, qc.lat);
  assert.ok(Math.hypot(c[0] - 300, c[1] - 225) < 150, 'QC near the middle');
});

test('points moved or removed by hand: no automatic point comes back there', needSample, () => {
  const P = plan(FEATURES, {});
  const g = P.points.find(p => p.kind === 'gcp' && p.segs.length > 1 && !p.pinned);
  const near = (Q, p, m) => Q.points.some(x => x.kind === 'gcp' && !x.pinned && Math.hypot((x.lon - p.lon) * 103000, (x.lat - p.lat) * 111000) < m);
  // removed: exactly that point goes, nothing takes its place and every other point stays where it was
  const R = plan(FEATURES, {}, [{ id: 'x1', kind: 'x', was: 'gcp', lon: g.lon, lat: g.lat }]);
  assert.ok(!near(R, g, 25), 'the removed point is gone');
  assert.deepEqual(R.unusedPins, []);
  assert.equal(R.stats.gcp, P.stats.gcp - 1);
  assert.equal(R.stats.qc, P.stats.qc);
  const at = Q => new Set(Q.points.map(p => p.kind + p.lon.toFixed(7) + ',' + p.lat.toFixed(7)));
  const before = at(P), after = at(R);
  assert.equal([...before].filter(k => !after.has(k)).length, 1, 'one point fewer, the rest unchanged');
  for (const i of g.segs) {
    assert.equal(R.segments[i].removed.gcp, 1);
    assert.equal(R.segments[i].gcp, P.segments[i].gcp - 1);
  }
  // a QC removed the same way; a segment below its minimum gets a warning, not an error
  const qc = P.points.find(p => p.kind === 'qc');
  const RQ = plan(FEATURES, { minQc: 1, qcRatio: 0 }, [{ id: 'x2', kind: 'x', was: 'qc', lon: qc.lon, lat: qc.lat }]);
  const sq = RQ.segments[qc.segs[0]];
  assert.equal(sq.qc, 0);
  assert.ok(sq.flags.some(f => f[0] === 'warn' && /removed by hand/.test(f[1])) && !sq.flags.some(f => f[0] === 'err'));
  // moved a quarter of the way to its block's middle: the pin is used and the old place stays clear
  const ring = P.segments[g.segs[0]].core[0], c = ring.reduce((a, p) => [a[0] + p[0] / ring.length, a[1] + p[1] / ring.length], [0, 0]);
  const M = plan(FEATURES, {}, [{ id: 'm1', kind: 'gcp', lon: g.lon + (c[0] - g.lon) / 4, lat: g.lat + (c[1] - g.lat) / 4, from: [g.lon, g.lat] }]);
  assert.ok(M.points.some(x => x.pin === 'm1'));
  assert.ok(!near(M, g, 25), 'no automatic point at the old place');
});

test('flight estimate: lines drawn match the estimate; a time only, no battery limit', needSample, () => {
  const P = plan(FEATURES, {});
  for (const s of P.segments.slice(0, 10)) assert.equal(E.flightLines(s.fly, {}).length, s.est.lines);
  assert.ok(P.segments.every(s => s.est.minutes > 0 && !s.flags.some(f => f[0] === 'time')));
  assert.ok(!('maxTime' in E.DEFAULTS) && !('overTime' in P.stats) && !('areaForTime' in E));
  const q = { ...DEF }, sq = a => [[[0, 0], [a, 0], [a, a], [0, a]]];
  const t1 = E.estimateFlight(sq(1000), q).minutes, t2 = E.estimateFlight(sq(1414), q).minutes;
  assert.ok(t1 > q.overhead && t2 > t1 * 1.5, `${t1} ${t2}`);
  assert.ok(E.estimateFlight(sq(1000), { ...q, speed: q.speed / 2 }).minutes > t1);
  // easting / northing back to latitude / longitude (typed into the point card)
  for (const key of ['psd93-utm40', 'wgs84-utm']) {
    const c = E.outputCrs(key, 56.7), xy = c.fwd(56.7, 21.9), ll = c.inv(xy[0], xy[1]);
    assert.ok(Math.abs(ll[0] - 56.7) < 1e-7 && Math.abs(ll[1] - 21.9) < 1e-7, key);       // within 1 cm (the datum shift drops heights)
  }
  const fp = E.flightParams(q);
  assert.ok(Math.abs(fp.gsd - 100 * 35.9 / 8192 / 35 * 100) < 1e-9);
});

test('corridor: pieces within the longest side, zig-zag GCPs, every piece controlled', () => {
  const fr = E.localFrame(56.48, 22.35);
  let p = [0, 0], dir = 0;
  const pts = [p];
  for (const [len, turn] of [[3000, 40], [2500, -100], [3500, 0]]) {
    p = [p[0] + Math.cos(dir * Math.PI / 180) * len, p[1] + Math.sin(dir * Math.PI / 180) * len];
    pts.push(p);
    dir += turn;
  }
  const feats = [{ id: 'r1', index: 1, name: 'Route A', geom: 'line', parts: [pts.map(q => fr.inv(q[0], q[1]))], include: true }];
  for (const q of [{}, { shared: false }, { corridorWidth: 60, gcpSpacing: 300, overlap: 30 }]) {
    const P = plan(feats, q), Q = { ...DEF, ...q };
    assert.ok(P.segments.length >= 5);
    for (const s of P.segments) {
      assert.equal(s.kind, 'corridor');
      assert.ok(s.dims[0] <= Q.maxLen + 1, `${s.name} ${s.dims[0]}`);
      assert.ok(s.gcp >= Q.minGcp, `${s.name} ${s.gcp} GCPs`);
      assert.ok(s.qc >= Q.minQc);
      // flown as passes along the centre line, not hatched across a bounding rectangle
      assert.equal(s.dims[1], Q.corridorWidth);
      const passes = E.corridorLines(s.line, Q.corridorWidth, Q);
      assert.equal(passes.length, s.est.lines);
      assert.equal(s.est.lines, Math.ceil(Q.corridorWidth / E.flightParams(Q).lineSp - 1e-9));
      assert.ok(s.est.minutes > Q.overhead && s.est.minutes < 60, `${s.name} ${s.est.minutes} min`);
    }
  }
});

test('a square splits into equal blocks; a hole is kept out of every block', () => {
  const fr = E.localFrame(57, 22);
  const sq = [[0, 0], [3000, 0], [3000, 2000], [0, 2000]], hole = [[1200, 800], [1800, 800], [1800, 1200], [1200, 1200]];
  const ll = r => r.map(p => fr.inv(p[0], p[1]));
  const feats = [{ id: 's', index: 0, name: 'Square', geom: 'polygon', parts: [[ll(sq), ll(hole)]], include: true }];
  const P = plan(feats, { area: 1, mode: 'target' });
  assert.deepEqual(invariants(P, feats, { area: 1, mode: 'target' }), []);
  const total = P.segments.reduce((t, s) => t + s.area, 0);
  assert.ok(Math.abs(total - (6e6 - 0.24e6)) < 1);
  const c = [1500, 1000];
  for (const s of P.segments) {
    const core = E.normalize(s.core.map(r => r.map(q => fr.fwd(q[0], q[1]))));
    assert.ok(!E.inPoly(c, core), `${s.name} covers the hole`);
  }
});

test('regularise: the outline only moves outwards, so none of the area of interest is lost', () => {
  const fr = E.localFrame(57, 22);
  // a block with a notch, a jagged side and a small spur
  const ring = [[0, 0], [1400, 0], [1400, 600], [1360, 640], [1410, 700], [1380, 760], [1400, 1000], [800, 1000], [800, 940], [600, 940], [600, 1000], [0, 1000], [0, 520], [-30, 500], [0, 480]];
  const P0 = E.normalize([ring]), A0 = E.polyArea(P0);
  const covers = (Q, P, tol = 0.05) => {
    const bad = [];
    for (const r of P) for (let i = 0; i < r.length; i++) {
      const a = r[i], b = r[(i + 1) % r.length];
      for (let t = 0; t <= 1; t += 0.125) {
        const p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
        if (!E.inPoly(p, Q) && E.boundaryDist(p, Q) > tol) bad.push(p);
      }
    }
    return bad;
  };
  const moved = (Q, P) => {
    let far = 0;
    for (const r of Q) for (let i = 0; i < r.length; i++) {
      const a = r[i], b = r[(i + 1) % r.length];
      for (let t = 0; t <= 1; t += 1 / 16) far = Math.max(far, E.boundaryDist([a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])], P));
    }
    return far;
  };
  // 20 m: every notch and spur is deeper than that, so the outline stays as it is
  assert.equal(E.regularize(P0, 20), null);
  for (const tol of [50, 120]) {
    const g = E.regularize(P0, tol);
    assert.ok(g && g.P.length, `regularised at ${tol} m`);
    const A = E.polyArea(g.P);
    assert.ok(A >= A0 - 1e-6, `area grew (${A} vs ${A0})`);
    assert.deepEqual(covers(g.P, P0), [], `the original lies inside the outline regularised at ${tol} m`);
    assert.ok(moved(g.P, P0) <= tol + 0.5, `the outline moved out ${moved(g.P, P0).toFixed(1)} m, more than ${tol} m`);
    assert.ok(g.P[0].length <= ring.length, 'not more corners than before');
  }
  // a near-rectangle becomes the rectangle, and keeps its hole
  const slant = E.normalize([[[0, 0], [1000, 0], [1000, 600], [0, 620]], [[400, 200], [600, 200], [600, 400], [400, 400]]]);
  const gr = E.regularize(slant, 50);
  assert.equal(gr.how, 'rectangle');
  assert.equal(gr.P.length, 2, 'the hole is kept');
  assert.equal(gr.P[0].length, 4);
  assert.deepEqual(covers(gr.P, slant), []);
  assert.ok(moved(gr.P, slant) <= 50.5);
  assert.equal(E.regularize(slant, 10), null, 'the rectangle would move the outline 20 m');
  // through the plan: the segments tile the regularised outline and cover the whole original area
  const feats = [{ id: 'r', index: 0, name: 'Notched', geom: 'polygon', parts: [[ring.map(p => fr.inv(p[0], p[1]))]], include: true }];
  const P = plan(feats, { regular: true, regTol: 50 });
  assert.equal(P.regular.length, 1);
  const R = P.regular[0];
  assert.ok(R.added >= 0 && R.added <= 0.5 * R.of, `added ${R.added} of ${R.of}`);
  assert.ok(Math.abs(P.stats.regAdded - R.added) < 1e-6);
  const cores = P.segments.map(s => E.normalize(s.core.map(r => r.map(q => fr.fwd(q[0], q[1])))));
  const sum = cores.reduce((t, c) => t + E.polyArea(c), 0);
  assert.ok(Math.abs(sum - (R.of + R.added)) < 1e-3 * R.of, `segments ${sum} vs regularised ${R.of + R.added}`);
  const lost = [];
  for (let y = 5; y < 1000; y += 23) for (let x = -25; x < 1410; x += 23) {
    const p = [x, y];
    if (E.inPoly(p, P0) && !cores.some(c => E.inPoly(p, c) || E.boundaryDist(p, c) < 0.05)) lost.push(p);
  }
  assert.deepEqual(lost, [], 'every part of the original area is in a segment');
  // off by default
  assert.equal(plan(feats, {}).regular.length, 0);
});

test('current defaults: a clean plan; QC points inside the frame and spread apart', needSample, () => {
  const P = E.plan(FEATURES, {});
  assert.deepEqual(invariants(P, FEATURES, { ...E.DEFAULTS }), []);
  assert.equal(P.warnings.length, 0);
  const fr = E.localFrame(57, 22);
  const Q = P.points.filter(p => p.kind === 'qc'), qx = Q.map(p => fr.fwd(p.lon, p.lat));
  for (const s of P.segments) {
    if (s.kind !== 'area') continue;
    const f = E.localFrame(...s.core[0][0]);
    const G = P.points.filter(p => p.kind === 'gcp' && p.segs.includes(s.id)).map(p => f.fwd(p.lon, p.lat));
    const mine = P.points.filter(p => p.kind === 'qc' && p.segs.includes(s.id)).map(p => f.fwd(p.lon, p.lat));
    assert.ok(G.length >= E.DEFAULTS.minGcp && mine.length >= E.DEFAULTS.minQc, `${s.name}: ${G.length} GCP, ${mine.length} QC`);
    const H = E.hull(G);
    if (Math.abs(E.ringArea(H)) > 0.12 * s.area) for (const x of mine) assert.ok(E.inRing(x, H), `${s.name}: QC outside its GCP frame`);
    // framed: no corner far outside its GCPs, even in a narrow block with a large edge distance
    const core = E.normalize(s.core.map(r => r.map(p => f.fwd(...p)))), mr = E.minRect(core), W = Math.min(mr.w, mr.h);
    for (const p of core[0]) if (!E.inRing(p, H)) assert.ok(E.boundaryDist(p, [H]) <= 0.6 * W + 1, `${s.name}: a corner ${Math.round(E.boundaryDist(p, [H]))} m outside its GCPs (width ${Math.round(W)} m)`);
    // the narrow YKC blocks: three GCPs as a broad triangle, not a bunch in the middle
    if (s.name === 'YKC_LOC_1-06' || s.name === 'YKC_LOC_1-09') {
      assert.equal(G.length, 3, `${s.name}: ${G.length} GCPs`);
      assert.ok(Math.abs(E.ringArea(H)) > 0.2 * s.area, `${s.name}: the GCP triangle covers ${Math.round(100 * Math.abs(E.ringArea(H)) / s.area)} % of it`);
    }
  }
  // no two QC points near each other, in one block or across a cut
  let near = Infinity;
  for (let i = 0; i < qx.length; i++) for (let j = i + 1; j < qx.length; j++) near = Math.min(near, Math.hypot(qx[i][0] - qx[j][0], qx[i][1] - qx[j][1]));
  assert.ok(near > 450, `two QC points ${Math.round(near)} m apart`);
});

test('QC points: several in one block are spread over it', () => {
  const fr = E.localFrame(57, 22);
  const r = [[0, 0], [2000, 0], [2000, 1000], [0, 1000]].map(p => fr.inv(p[0], p[1]));
  const feats = [{ id: 'b', index: 0, name: 'Block', geom: 'polygon', parts: [[r]], include: true }];
  for (const qcRatio of [1, 2]) {
    const P = E.plan(feats, { area: 2, mode: 'min', qcRatio, qcDensity: 0, shared: false });
    for (const s of P.segments) {
      const Q = P.points.filter(p => p.kind === 'qc' && p.segs.includes(s.id)).map(p => fr.fwd(p.lon, p.lat));
      const G = P.points.filter(p => p.kind === 'gcp' && p.segs.includes(s.id)).map(p => fr.fwd(p.lon, p.lat));
      if (Q.length < 2) continue;
      const spacing = Math.sqrt(s.area / Q.length);
      for (let i = 0; i < Q.length; i++) for (let j = i + 1; j < Q.length; j++) {
        const d = Math.hypot(Q[i][0] - Q[j][0], Q[i][1] - Q[j][1]);
        assert.ok(d > 0.4 * spacing, `${s.name}: ${Q.length} QC, two ${Math.round(d)} m apart (spacing ${Math.round(spacing)} m)`);
      }
      for (const x of Q) assert.ok(Math.min(...G.map(g => Math.hypot(g[0] - x[0], g[1] - x[1]))) > 0.2 * spacing, `${s.name}: QC next to a GCP`);
    }
  }
});

test('regressions: thin strip, small wellpad, closed loop corridor, zombie pin, southern UTM, flightParams clamps', () => {
  const fr = E.localFrame(57, 22);
  const ll = r => r.map(p => fr.inv(p[0], p[1]));

  // 1. Thin elongated polygon with fixed perpendicular cut angle must not crash stripCounts
  const thin = [{ id: 'thin', index: 0, name: 'ThinStrip', geom: 'polygon', include: true,
    parts: [[ll([[0, 0], [100, 0], [100, 5000], [0, 5000]])]] }];
  const pThin = E.plan(thin, { area: 1, mode: 'target', angleMode: 'fixed', angle: 90 });
  assert.equal(pThin.warnings.length, 0);
  assert.ok(pThin.segments.length >= 3);
  for (const s of pThin.segments) assert.ok(s.dims[0] <= 2005);

  // 2. Small 80x80 m wellpad with default 60 m inset still gets all 3 required GCPs and 1 QC
  const pad = [{ id: 'pad', index: 0, name: 'Wellpad', geom: 'polygon', include: true,
    parts: [[ll([[0, 0], [80, 0], [80, 80], [0, 80]])]] }];
  const pPad = E.plan(pad, {});
  assert.equal(pPad.segments.length, 1);
  assert.ok(pPad.segments[0].gcp >= 3, `wellpad got ${pPad.segments[0].gcp} GCPs`);
  assert.ok(pPad.segments[0].qc >= 1, `wellpad got ${pPad.segments[0].qc} QC`);
  assert.equal(pPad.segments[0].flags.filter(f => f[0] === 'err').length, 0);

  // 3. Short closed-loop corridor keeps all 4 legs (bufferLine/subLine do not drop closing vertex)
  const loop = [[0, 0], [300, 0], [300, 300], [0, 300], [0, 0]].map(p => fr.inv(p[0], p[1]));
  const pLoop = E.plan([{ id: 'loop', index: 0, name: 'Loop', geom: 'line', include: true, parts: [loop] }], {});
  assert.equal(pLoop.segments.length, 1);
  assert.equal(pLoop.segments[0].line.length, 5);
  assert.ok(pLoop.segments[0].dims[0] >= 1200, `loop len ${pLoop.segments[0].dims[0]}`);

  // 4. Pin dragged 10 m outside an area is reported in unusedPins (never a 0-segment zombie point)
  const sq = [{ id: 'sq', index: 0, name: 'Sq', geom: 'polygon', include: true,
    parts: [[ll([[0, 0], [1000, 0], [1000, 1000], [0, 1000]])]] }];
  const outPt = fr.inv(-10, 500);
  const pOut = E.plan(sq, {}, [{ id: 'p1', kind: 'gcp', lon: outPt[0], lat: outPt[1] }]);
  assert.deepEqual(pOut.unusedPins, ['p1']);
  assert.equal(pOut.points.filter(p => p.segs.length === 0).length, 0);

  // 5. Zero-length corridor emits a warning cleanly
  const pZero = E.plan([{ id: 'z', index: 0, name: 'ZeroLine', geom: 'line', include: true, parts: [[[57, 22], [57, 22]]] }], {});
  assert.equal(pZero.segments.length, 0);
  assert.ok(pZero.warnings.length === 1);

  // 6. Southern Hemisphere UTM & PSD93 UTM 39N
  const cs = E.outputCrs('wgs84-utm', 18.4, -33.9);
  assert.equal(cs.code, 'EPSG:32734');
  const [es, ns] = cs.fwd(18.4, -33.9);
  assert.ok(ns > 6000000);
  const [lons, lats] = cs.inv(es, ns);
  assert.ok(Math.abs(lons - 18.4) < 1e-7 && Math.abs(lats - (-33.9)) < 1e-7);
  const c39 = E.outputCrs('psd93-utm39', 53.5, 17.5);
  assert.equal(c39.code, 'EPSG:3439');
  const [lo39, la39] = c39.inv(...c39.fwd(53.5, 17.5));
  assert.ok(Math.abs(lo39 - 53.5) < 1e-7 && Math.abs(la39 - 17.5) < 1e-7);

  // 7. Extreme flightParams values (side=100, front=100) stay clamped and never divide by zero
  const fp = E.flightParams({ ...E.DEFAULTS, side: 100, front: 100, alt: 0, interval: 0 });
  assert.ok(Number.isFinite(fp.lineSp) && fp.lineSp > 0);
  assert.ok(Number.isFinite(fp.shotSp) && fp.shotSp > 0);
  assert.ok(Number.isFinite(fp.speed) && fp.speed >= 1);
});

test('v1.1 regressions: acute thin diamond, unshared repulsion, center anchor, antimeridian, concave balance, naming', () => {
  const fr = E.localFrame(57.1, 21.815);
  const ll = r => r.map(p => fr.inv(p[0], p[1]));

  // 1. Acute narrow diamond (~0.106 km², 933 x 208 m) must NOT explode to 12 GCPs
  const diamond = [{ id: 'd1', index: 0, name: 'AOI-2-01', geom: 'polygon', include: true, parts: [[[
    [57.098164221, 21.811596157], [57.098665551, 21.812113937], [57.099045452, 21.815188985],
    [57.098466366, 21.820107186], [57.097022166, 21.815187598],
  ]]] }];
  const pd = E.plan(diamond, { area: 0.8, mode: 'target', overlap: 20, density: 4, minGcp: 4, minQc: 2, shared: false, gcpApartMode: 'fixed', gcpApart: 500, inset: 60 });
  assert.equal(pd.segments.length, 1);
  assert.equal(pd.segments[0].name, 'AOI-2-01', 'already-numbered single segment keeps its name');
  assert.equal(pd.segments[0].gcp, 4, `narrow acute diamond got ${pd.segments[0].gcp} GCPs instead of 4`);
  assert.equal(pd.segments[0].qc, 2);

  // 2. Unshared adjacent blocks with fixed 500 m spacing must NOT repel each other into extra GCPs
  const grid2 = [{ id: 'g2', index: 0, name: 'Grid', geom: 'polygon', include: true,
    parts: [[ll([[0, 0], [1800, 0], [1800, 1800], [0, 1800]])]] }];
  const pg = E.plan(grid2, { area: 0.8, mode: 'target', overlap: 20, density: 0, minGcp: 4, minQc: 2, shared: false, gcpApartMode: 'fixed', gcpApart: 500, inset: 60 });
  assert.equal(pg.segments.length, 4);
  for (const s of pg.segments) assert.equal(s.gcp, 4, `${s.name} got ${s.gcp} GCPs`);

  // 3. Center anchor GCP with 5 GCPs places 1 interior anchor + 4 framing points on both quad and triangle
  const tri = [{ id: 'tri', index: 0, name: 'Tri', geom: 'polygon', include: true,
    parts: [[ll([[0, 0], [1200, 0], [600, 1100]])]] }];
  const pt = E.plan(tri, { area: 1, minGcp: 5, density: 0, shared: false, centerGcp: true });
  const tCore = E.normalize([[[0, 0], [1200, 0], [600, 1100]]]);
  const tGcps = pt.points.filter(p => p.kind === 'gcp').map(p => fr.fwd(p.lon, p.lat));
  assert.equal(tGcps.length, 5);
  const maxDepth = Math.max(...tGcps.map(p => E.boundaryDist(p, tCore)));
  assert.ok(maxDepth > 240, `5-GCP triangle has a deep center anchor (depth ${Math.round(maxDepth)} m)`);

  // 4. Antimeridian polygon (179.99° to -179.99°) plans cleanly without projection explosion
  const anti = [{ id: 'am', index: 0, name: 'Fiji', geom: 'polygon', include: true, parts: [[[
    [179.99, -16.5], [-179.99, -16.5], [-179.99, -16.48], [179.99, -16.48],
  ]]] }];
  const pa = E.plan(anti, { area: 1, mode: 'target' });
  assert.equal(pa.warnings.length, 0);
  assert.ok(pa.segments.length >= 1 && pa.stats.area > 4e6 && pa.stats.area < 6e6, `antimeridian area ${pa.stats.area}`);

  // 5. Concave asymmetric fork balances multi-component strips accurately via balanceStrip + opposite sweep
  const fork = [[0, 0], [2200, 0], [2200, 1800], [1500, 1800], [1500, 700], [900, 700], [900, 1800], [0, 1800]];
  const pc = E.plan([{ id: 'fork', index: 0, name: 'Fork', geom: 'polygon', include: true, parts: [[ll(fork)]] }],
    { area: 0.55, mode: 'target', align: false, zones: false, angleMode: 'fixed', angle: 90 });
  const ideal = pc.stats.area / pc.segments.length;
  const maxErr = Math.max(...pc.segments.map(s => Math.abs(s.area - ideal) / ideal));
  assert.ok(maxErr < 0.005, `concave fork max area error ${(maxErr * 100).toFixed(2)}%`);

  // 6. Corridor with shared=false: manual GCP in overlap belongs to only 1 segment
  const line = [[0, 0], [3600, 0]].map(p => fr.inv(p[0], p[1]));
  const midPt = fr.inv(1800, 0);
  const pCor = E.plan([{ id: 'c1', index: 0, name: 'Pipe', geom: 'line', include: true, parts: [line] }],
    { shared: false, maxLen: 2000, overlap: 40 }, [{ id: 'mp', kind: 'gcp', lon: midPt[0], lat: midPt[1] }]);
  const mp = pCor.points.find(p => p.pin === 'mp');
  assert.ok(!mp || mp.segs.length <= 1, 'unshared corridor manual GCP must not be shared across segments');

  // 7. Rectangular block (aspect 2.0 <= 2.5): interior 5th GCP sits right near the geometric centroid
  const rCore = E.normalize([[[0, 0], [600, 0], [600, 1200], [0, 1200]]]);
  const pRect = E.plan([{ id: 'r1', index: 0, name: 'Rect', geom: 'polygon', include: true, parts: [[ll(rCore[0])]] }],
    { area: 0.8, mode: 'target', minGcp: 5, minQc: 2, shared: false, centerGcp: true });
  const rGcps = pRect.points.filter(p => p.kind === 'gcp').map(p => fr.fwd(p.lon, p.lat));
  assert.equal(rGcps.length, 5);
  const midGcp = rGcps.reduce((best, p) => E.boundaryDist(p, rCore) > E.boundaryDist(best, rCore) ? p : best, rGcps[0]);
  assert.ok(Math.hypot(midGcp[0] - 300, midGcp[1] - 600) < 25, `rectangular middle GCP drifted (${midGcp[0].toFixed(1)}, ${midGcp[1].toFixed(1)})`);
});

test('regional CRS recommendations, camera footprints, overlap grid & EO parser', () => {
  const recOm = E.recommendCrs(58.5, 23.6);
  assert.deepEqual(recOm.top.map(c => c.code), ['EPSG:3440', 'EPSG:9296', 'EPSG:32640']);
  assert.equal(E.recommendCrs(11.5, 48.1).top[0].code, 'EPSG:25832');
  assert.equal(E.recommendCrs(-105, 39.7).top[0].code, 'EPSG:26913');
  assert.equal(E.recommendCrs(151.2, -33.9).top[0].code, 'EPSG:7856');

  const fr = E.localFrame(57.1, 22.0);
  const sq = [[[0, 0], [500, 0], [500, 500], [0, 500]]].map(r => r.map(p => fr.inv(p[0], p[1])));
  const plan = E.plan([{ id: 's1', index: 0, name: 'Sq', geom: 'polygon', include: true, parts: [sq] }], { area: 1, camera: 'm3e', alt: 100 });
  const fps = E.cameraFootprints(plan, { camera: 'm3e', alt: 100 });
  assert.ok(fps.length > 5);
  assert.equal(fps[0].ring.length, 4);
  assert.ok(fps[0].segId != null);
  const ov = E.overlapGrid(fps, 20);
  assert.ok(ov.stats.meanOverlap > 2);

  const eo = E.parseEoCsv('Image,Lat,Lon,Alt,Yaw,Pitch,Roll\nIMG1,22.0,57.1,100,0,-90,0\nIMG2,22.001,57.1,100,0,-90,0');
  assert.equal(eo.stations.length, 2);
  assert.equal(eo.stations[0].pitch, 0);
});
