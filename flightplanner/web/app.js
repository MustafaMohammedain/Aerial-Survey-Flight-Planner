/* Flight Planner page: input list, parameters, the map, result tables and the export.
   The plan itself is made by engine.js in a worker (worker.js); the local server reads and writes files. */
'use strict';
(() => {
  const E = window.FPEngine;
  const $ = id => document.getElementById(id);
  const h = (tag, attrs, ...kids) => {
    const el = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs || {})) {
      if (v == null || v === false) continue;
      if (k === 'class') el.className = v;
      else if (k === 'html') el.innerHTML = v;
      else if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
      else el.setAttribute(k, v === true ? '' : v);
    }
    for (const c of kids.flat()) if (c != null && c !== false) el.append(c.nodeType ? c : document.createTextNode(String(c)));
    return el;
  };
  const esc = s => String(s == null ? '' : s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
  const parseNum = raw => {
    let t = String(raw == null ? '' : raw).trim().replace(/\s+/g, '');
    if (!t) return NaN;
    if (t.includes(',') && t.includes('.')) t = t.replace(/,/g, '');
    else if (t.includes(',')) t = /,\d{3}(?:,|$)/.test(t) ? t.replace(/,/g, '') : t.replace(',', '.');
    return Number(t);
  };
  const fmt = (v, d = 0) => Number(v).toLocaleString('en-US', { minimumFractionDigits: d, maximumFractionDigits: d });
  const km2 = m2 => fmt(m2 / 1e6, m2 < 1e7 ? 3 : 2);
  const hm = min => { const t = Math.round(min); return t >= 60 ? `${Math.floor(t / 60)} h ${String(t % 60).padStart(2, '0')}` : `${t} min`; };
  const PAGE_ID = Math.random().toString(36).slice(2, 10);

  async function api(path, body) {
    const r = await fetch(path, { method: 'POST', headers: { 'X-Token': window.TOKEN, 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    let j;
    try { j = await r.json(); } catch (e) { throw new Error(`The Flight Planner server did not answer (${r.status}).`); }
    if (j && j.error) throw new Error(j.error);
    return j;
  }

  // ------------------------------------------------------------------------------------------------
  // state
  // ------------------------------------------------------------------------------------------------
  const PALETTE = ['#4fb39a', '#e5a23a', '#7e8cf2', '#e5687a', '#59b7e8', '#b88cf0', '#9ccf5a', '#f08a4b'];
  const COL = { gcp: '#f04747', qc: '#1fb3e0', base: '#f5b82e', zone: '#ff6bd6', ref: '#d0d0d0', pin: '#3e6ae1', reg: '#ff9a3d' };
  const KIND = { gcp: 'GCP', qc: 'QC', base: 'Base', x: 'Removed' };
  // the point icons: the same images on the map, in the tables, the legend and the buttons
  const ICON = { gcp: '/web/icons/gcp.png', qc: '/web/icons/qc.png', base: '/web/icons/base.png', x: '/web/icons/removed.png' };
  const SYM = {
    gcp: `<img class="psym" src="${ICON.gcp}" alt="GCP">`,
    qc: `<img class="psym" src="${ICON.qc}" alt="QC">`,
    base: `<img class="psym" src="${ICON.base}" alt="Base">`,
    x: `<img class="psym" src="${ICON.x}" alt="Removed">`,
    pin: `<svg viewBox="0 0 24 24" class="psym"><circle cx="12" cy="12" r="5.5" fill="${COL.pin}" stroke="#fff" stroke-width="2"/></svg>`,
  };
  const symOf = p => SYM[p.kind] || '';
  const LAYERS = [
    ['aoi', 'Area of interest'], ['segs', 'Flight polygons (with overlap)'], ['cores', 'Segment cuts (without overlap)'], ['zones', 'Orientation zones'],
    ['lines', 'Flight lines of the selected segment'], ['footprints', 'Camera footprints'], ['centers', 'Projection centres'], ['overlap', 'Overlap heatmap'],
    ['gcp', 'GCPs'], ['qc', 'QC points'], ['bases', 'Base stations'], ['ranges', 'Base station ranges'], ['labels', 'Labels'],
  ];
  const OUTPUTS = [
    ['wpmlKmz', 'DJI WPML Waypoint Missions (.kmz)', 'executable flight lines & shutter triggers for DJI Pilot 2 / FlightHub 2'],
    ['segments', 'Segment KMLs for DJI Pilot 2', 'one polygon per file, in the StandardKML layout'],
    ['pointsCsv', 'Control points CSV', 'GCP, QC and base: latitude / longitude and easting / northing'],
    ['pointsKml', 'Control points KML', 'to stake out or load on a controller; both coordinate systems in each point'],
    ['summary', 'Segments CSV (optional)', 'area, size, points and flight estimate per segment'],
    ['geojson', 'GeoJSON (optional)', 'segments and points for GIS'],
    ['settings', 'Plan settings (optional)', 'the parameters, to repeat the plan'],
  ];
  // easting / northing systems; latitude / longitude (WGS 84) is always shown and written next to them
  const gridKey = k => {
    try { if (k && E.outputCrs(k)) return k; } catch (e) { /* fallback */ }
    return 'psd93-utm40';
  };
  const SETTINGS_SCHEMA = 2;
  const DEF_UI = {
    theme: 'dark', basemap: 'imagery', tab: 'segments', ptCrs: 'psd93-utm40', ptFilter: 'all', segFilter: 'all', fold: {}, adv: {}, legend: false,
    layers: { aoi: true, segs: true, cores: false, zones: true, lines: true, footprints: false, centers: false, overlap: false, gcp: true, qc: true, bases: true, ranges: false, labels: true },
  };
  const DEF_EXPORT = {
    outputs: { wpmlKmz: true, segments: true, pointsCsv: true, pointsKml: true, summary: false, geojson: false, settings: false },
    csvLayout: 'full', crs: 'psd93-utm40',
  };

  const S = {
    settings: {}, sources: [], features: [], gen: 0, params: { ...E.DEFAULTS }, pins: [], plan: null,
    sel: null, selPoint: null, selFeature: null, hover: null, mode: null, follow: null,
    reviewed: {},                       // segment name -> its area when it was marked (a changed segment needs a new look)
    edited: new Set(),                  // ids of segments with points edited by hand
    undo: [], redo: [],
    segSearch: '', ptSearch: '', segSort: { key: 'id', dir: 1 }, ptSort: { key: 'order', dir: 1 },
    measure: [], measureCur: null, droppedFiles: null, eoStations: null, ovCache: null,
    ui: structuredClone(DEF_UI), export: structuredClone(DEF_EXPORT), folder: '', name: '', folderSet: false, sample: '',
  };
  const fileKey = () => S.sources.map(s => s.path || s.name).join('|');

  let saveTimer = 0;
  function buildSettingsPatch() {
    const files = S.settings.files || (S.settings.files = {});
    const key = fileKey();
    if (key && S.sources.some(s => s.path)) {
      files[key] = {
        t: Date.now(), pins: S.pins, reviewed: S.reviewed,
        exclude: S.features.filter(f => f.usable && !f.include).map(f => f.id.split('.')[1]),
        angles: Object.fromEntries(S.features.filter(f => f.angle !== '').map(f => [f.id.split('.')[1], f.angle])),
        folder: S.folderSet ? S.folder : '', name: S.name,
      };
      const keys = Object.keys(files).sort((a, b) => (files[b].t || 0) - (files[a].t || 0));
      for (const k of keys.slice(25)) delete files[k];
    }
    return { schema: SETTINGS_SCHEMA, params: S.params, ui: S.ui, export: S.export, files };
  }
  function saveSettings() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(() => {
      saveTimer = 0;
      api('/api/settings', buildSettingsPatch()).catch(() => {});
    }, 500);
  }

  // ------------------------------------------------------------------------------------------------
  // toasts and dialogs
  // ------------------------------------------------------------------------------------------------
  function toast(text, kind = '', ms) {
    const el = h('div', { class: 'toast ' + kind }, text);
    $('toasts').append(el);
    setTimeout(() => el.remove(), ms || (kind === 'err' ? 11000 : 5000));
    el.addEventListener('click', () => el.remove());
  }
  function dialog(html, buttons) {
    return new Promise(resolve => {
      $('dlgBody').innerHTML = html;
      const box = $('dlgBtns');
      box.innerHTML = '';
      const close = v => { $('modal').hidden = true; document.removeEventListener('keydown', key, true); resolve(v); };
      const key = e => { if (e.key === 'Escape') { e.stopPropagation(); close(null); } };
      buttons.forEach(([label, value, cls]) => box.append(h('button', { class: 'btn ' + (cls || ''), onclick: () => close(value) }, label)));
      $('modal').hidden = false;
      document.addEventListener('keydown', key, true);
      $('modal').onclick = e => { if (e.target === $('modal')) close(null); };
      const last = box.lastElementChild;
      if (last) last.focus();
    });
  }

  // ------------------------------------------------------------------------------------------------
  // parameters
  // ------------------------------------------------------------------------------------------------
  const rows = {};          // key -> {row, input, set()}
  function numRow(k, label, unit, o = {}) {
    const input = h('input', { type: 'text', inputmode: 'decimal', class: o.w || '', spellcheck: 'false', 'aria-label': label });
    const box = h('span', { class: 'nin' }, input, unit ? h('span', null, unit) : null);
    const row = h('div', { class: 'prow' + (o.sub ? ' sub' : '') }, h('label', o.hint ? { class: 'tipd', title: o.hint } : null, label), box);
    const show = () => { input.value = fmtNum(S.params[k], o.dec); box.classList.remove('bad'); };
    const read = () => {
      const v = parseNum(input.value);
      const ok = input.value.trim() !== '' && Number.isFinite(v) && v >= (o.min ?? -Infinity) && v <= (o.max ?? Infinity) && (!o.int || Number.isInteger(v));
      box.classList.toggle('bad', !ok);
      if (ok && v !== S.params[k]) { S.params[k] = v; changed(k); }
    };
    input.addEventListener('input', read);
    input.addEventListener('blur', show);
    input.addEventListener('keydown', e => {
      if (e.key !== 'ArrowUp' && e.key !== 'ArrowDown') return;
      e.preventDefault();
      const step = (o.step || 1) * (e.shiftKey ? 10 : 1) * (e.key === 'ArrowUp' ? 1 : -1);
      let v = Math.round(((+S.params[k] || 0) + step) / (o.step || 1)) * (o.step || 1);
      v = Math.min(o.max ?? Infinity, Math.max(o.min ?? -Infinity, +v.toFixed(6)));
      S.params[k] = v; show(); changed(k);
    });
    rows[k] = { row, input, set: show, label: row.querySelector('label') };
    show();
    return row;
  }
  function fmtNum(v, dec) {
    if (v == null || v === '') return '';
    if (dec != null) return String(+(+v).toFixed(dec));
    return String(+(+v).toFixed(6));
  }
  function segRow(k, label, options, o = {}) {
    const seg = h('div', { class: 'seg' }, options.map(([v, t, tt]) => h('button', { 'data-v': v, type: 'button', title: tt || null }, t)));
    const row = h('div', { class: 'prow' + (o.sub ? ' sub' : '') }, h('span', o.hint ? { class: 'lbl tipd', title: o.hint } : { class: 'lbl' }, label), seg);
    const show = () => seg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.v === String(S.params[k]))));
    seg.addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; S.params[k] = b.dataset.v; show(); changed(k); });
    rows[k] = { row, set: show };
    show();
    return row;
  }
  function toggleRow(k, label, hint) {
    const input = h('input', { type: 'checkbox', class: 'toggle', 'aria-label': label });
    const row = h('label', { class: 'prow' }, h('span', hint ? { class: 'lbl tipd', title: hint } : { class: 'lbl' }, label), input);
    const show = () => { input.checked = !!S.params[k]; };
    input.addEventListener('change', () => { S.params[k] = input.checked; changed(k); });
    rows[k] = { row, input, set: show };
    show();
    return row;
  }
  function selectRow(k, label, options) {
    const sel = h('select', { 'aria-label': label }, options.map(([v, t]) => h('option', { value: v }, t)));
    const row = h('div', { class: 'prow' }, h('span', { class: 'lbl' }, label), sel);
    const show = () => { sel.value = S.params[k]; };
    sel.addEventListener('change', () => { S.params[k] = sel.value; changed(k); });
    rows[k] = { row, set: show };
    show();
    return row;
  }
  /* the settings that are seldom changed fold away under Advanced; open or closed is remembered per section */
  const adv = (key, ...kids) => {
    const d = h('details', { class: 'more-p', 'data-adv': key }, h('summary', { html: '<svg viewBox="0 0 24 24"><path d="m9 6 6 6-6 6"/></svg>Advanced' }), h('div', { class: 'adv-b' }, ...kids));
    d.addEventListener('toggle', () => { if (!!S.ui.adv[key] !== d.open) { S.ui.adv[key] = d.open; saveSettings(); } });
    return d;
  };

  function buildParams() {
    $('segFields').append(
      numRow('area', 'Segment size', 'km²', { min: 0.01, max: 500, step: 0.05, w: 'w4' }),
      segRow('mode', 'The size is the', [
        ['min', 'Min', 'No segment is smaller than this (unless the whole part is): the count is rounded down and the area shared out evenly'],
        ['target', 'Target', 'Segments as close to this size as the shape allows; offcuts join a neighbour'],
        ['max', 'Max', 'No segment is larger than this: the count is rounded up and the area shared out evenly']], { sub: true }),
      numRow('overlap', 'Overlap between segments', 'm', { min: 0, max: 500, step: 5, hint: 'Each segment reaches half of it past the cut, so neighbours overlap by the full amount' }),
      h('div', { id: 'routeSeg' }, numRow('corridorWidth', 'Route corridor width', 'm', { min: 2, max: 5000, step: 10 })),
      adv('segments',
        numRow('maxLen', 'Longest side of a segment', 'm', { min: 50, max: 50000, step: 50, int: false,
          hint: 'The manual limits a flight block to 2 km on its longest side. A longer segment is halved, even when that makes it smaller than the segment size.' }),
        segRow('angleMode', 'Cut direction', [['auto', 'Auto', 'Every direction is tried for each part, and the one with the most compact, even segments kept'], ['fixed', 'Fixed', 'One azimuth for every part (an area can still have its own in the list above)']]),
        numRow('angle', 'Azimuth of the cuts', '°', { min: 0, max: 180, step: 5, sub: true }),
        toggleRow('zones', 'Zones for bent areas', 'A part with arms in different directions (an L, a T, a bend) is split at its inner corners, and each zone gets its own cut direction'),
        toggleRow('align', 'Line up the cuts', 'Where the segment size allows, the cuts of neighbouring strips meet in one line, so one GCP serves four segments instead of two GCPs a short way apart'),
        numRow('offcut', 'Join offcuts smaller than', '% of size', { min: 0, max: 99, step: 5, w: 'w2', hint: 'Target and max mode: a leftover piece smaller than this joins its neighbour' }),
        toggleRow('regular', 'Regularise outlines (experimental)', 'Fills notches and straightens a jagged outline before it is cut, outwards only, so none of the area of interest is lost. The added strip is flown too; the map shows the new outline dashed.'),
        numRow('regTol', 'Outline may move out by', 'm', { min: 5, max: 1000, step: 5, sub: true, w: 'w2' })),
    );
    $('ctlFields').append(
      numRow('minGcp', 'GCPs per segment', '', { min: 0, max: 50, step: 1, int: true, w: 'w2',
        hint: 'Number of GCPs framing each segment. For area-based density (per km²), see Advanced.' }),
      numRow('minQc', 'QC points per segment', '', { min: 0, max: 50, step: 1, int: true, w: 'w2',
        hint: 'Check points placed inside each segment\'s GCP frame' }),
      toggleRow('shared', 'Share GCPs between segments', 'GCPs on a common edge serve the segments on both sides, so fewer points are surveyed'),
      h('div', { id: 'routeCtl' },
        numRow('gcpSpacing', 'Route GCP spacing', 'm', { min: 20, max: 10000, step: 50 })),
      adv('control',
        numRow('sharedPerEdge', 'Shared GCPs per common edge', '', { min: 0, max: 9, step: 1, int: true, w: 'w2', hint: '2: the two ends of the edge; 3 adds its middle' }),
        toggleRow('centerGcp', 'Anchor GCP in centre', 'Keeps one GCP near the middle of each block (when it has 4+ GCPs and enough room) to prevent vertical doming/bowling in photogrammetry.'),
        numRow('density', 'GCP density, at least', 'per km²', { min: 0, max: 100, step: 0.5, w: 'w2', hint: 'Optional per-km² floor for larger segments. 0: use only GCPs per segment above' }),
        numRow('qcRatio', 'One QC point for every', 'GCPs', { min: 0, max: 20, step: 1, w: 'w2', hint: 'Extra QC points when a segment has many GCPs. 0: only QC points per segment above' }),
        numRow('qcDensity', 'QC density, at least', 'per km²', { min: 0, max: 100, step: 0.5, w: 'w2', hint: 'Optional per-km² floor for larger segments. 0: only QC points per segment above' }),
        segRow('gcpApartMode', 'Min GCP spacing', [
          ['auto', 'Auto', 'Scales spacing dynamically from segment size and GCP count'],
          ['fixed', 'Fixed', 'Use a fixed minimum distance in metres below']], { hint: 'Keeps automatic GCPs from crowding close together' }),
        numRow('gcpApart', 'Keep GCPs apart, at least', 'm', { min: 0, max: 2000, step: 25, w: 'w2', sub: true,
          hint: 'Fixed minimum distance between automatic GCPs. 0: off' }),
        numRow('inset', 'Distance from the area edge', 'm', { min: 0, max: 1000, step: 5, w: 'w2', hint: 'GCPs and QC points keep this far inside the area of interest. In a narrow segment it shrinks to 15 % of the segment width, so the points still frame it.' }),
        h('div', { id: 'routeCtlAdv' },
          numRow('bend', 'Extra GCP at bends over', '°', { min: 1, max: 180, step: 5, w: 'w2' }))),
    );
    $('baseFields').append(
      toggleRow('bases', 'Place base stations', 'D-RTK points, each covering the segments within its range'),
      numRow('baseRange', 'Range', 'km', { min: 0.1, max: 50, step: 0.5, w: 'w2', sub: true }),
    );
    const cams = Object.entries(E.CAMERAS).map(([k, c]) => [k, c.label]).concat([['custom', 'Custom camera']]);
    $('flightFields').append(
      selectRow('camera', 'Camera', cams),
      h('div', { id: 'customCam' },
        numRow('sw', 'Sensor width', 'mm', { min: 1, max: 100, step: 0.1, sub: true, w: 'w2' }),
        numRow('sh', 'Sensor height', 'mm', { min: 1, max: 100, step: 0.1, sub: true, w: 'w2' }),
        numRow('focal', 'Focal length', 'mm', { min: 1, max: 600, step: 1, sub: true, w: 'w2' }),
        numRow('px', 'Image width', 'px', { min: 100, max: 50000, step: 1, int: true, sub: true }),
        numRow('interval', 'Shortest photo interval', 's', { min: 0.1, max: 30, step: 0.1, sub: true, w: 'w2' })),
      numRow('alt', 'Flight altitude', 'm', { min: 10, max: 1500, step: 10 }),
      adv('flight',
        numRow('front', 'Front overlap', '%', { min: 0, max: 95, step: 5, w: 'w2' }),
        numRow('side', 'Side overlap', '%', { min: 0, max: 95, step: 5, w: 'w2' }),
        numRow('speed', 'Speed, at most', 'm/s', { min: 1, max: 30, step: 1, w: 'w2' }),
        numRow('turn', 'Turn at each line end', 's', { min: 0, max: 60, step: 1, w: 'w2' }),
        numRow('overhead', 'Take-off, climb and landing', 'min', { min: 0, max: 30, step: 0.5, w: 'w2' })),
    );
    // sections fold away; the summary in the header says what is set
    document.querySelectorAll('.sec.fold').forEach(sec => {
      const k = sec.dataset.sec;
      sec.querySelector('.sec-h').addEventListener('click', () => {
        S.ui.fold[k] = sec.classList.toggle('closed');
        saveSettings();
      });
    });
    $('resetBtn').addEventListener('click', async () => {
      const ok = await dialog('<h2>Reset the parameters?</h2><p>Every segment, control point and flight setting goes back to its default. The area list and moved points stay.</p>',
        [['Cancel', false, 'ghost'], ['Reset', true, 'primary']]);
      if (!ok) return;
      S.params = { ...E.DEFAULTS };
      for (const r of Object.values(rows)) r.set();
      changed('*');
    });
  }

  function refreshParamState() {
    const p = S.params;
    const dis = (k, off) => { rows[k].row.classList.toggle('dis', !!off); rows[k].input.disabled = !!off; };
    dis('angle', p.angleMode !== 'fixed');
    dis('offcut', p.mode === 'min');
    dis('baseRange', !p.bases);
    dis('sharedPerEdge', !p.shared);
    dis('gcpApart', p.gcpApartMode !== 'fixed');
    dis('regTol', !p.regular);
    $('customCam').hidden = p.camera !== 'custom';
    const routes = S.features.some(f => f.include && f.geom === 'line');
    $('routeSeg').hidden = $('routeCtl').hidden = $('routeCtlAdv').hidden = !routes;
    const fp = E.flightParams({ ...E.DEFAULTS, ...p });
    $('flightReadout').innerHTML = `<div>GSD<b>${fmt(fp.gsd, 2)} cm</b></div><div>Line spacing<b>${fmt(fp.lineSp, 0)} m</b></div><div>Speed<b>${fmt(fp.speed, 1)} m/s</b></div>`;
    // what each folded section holds, in its header
    const cam = p.camera === 'custom' ? 'custom camera' : (E.CAMERAS[p.camera] || {}).label || '';
    $('sum-segments').textContent = `${fmt(p.area, 2)} km² ${p.mode} · ${fmt(p.overlap)} m overlap${p.regular ? ' · regularised' : ''}`;
    $('sum-control').textContent = `${fmt(p.minGcp)} GCP/seg · ${fmt(p.minQc)} QC/seg · ${p.shared ? 'shared' : 'own'}${p.density > 0 ? ` · ≥${fmt(p.density, 1)}/km²` : ''}`;
    $('sum-base').textContent = p.bases ? `${fmt(p.baseRange, 1)} km range` : 'off';
    $('sum-flight').textContent = `${fmt(p.alt)} m · ${fmt(fp.gsd, 2)} cm · ${cam}`;
  }
  function applyFold() { document.querySelectorAll('.sec.fold').forEach(sec => sec.classList.toggle('closed', !!S.ui.fold[sec.dataset.sec])); }

  function changed(k) {
    refreshParamState();
    saveSettings();
    if (['alt', 'front', 'side', 'camera', 'sw', 'sh', 'focal', 'px', 'interval', 'corridorWidth', '*'].includes(k)) { S.lines = null; S.ovCache = null; }
    schedule(k === '*' ? 0 : 160);
  }

  // ------------------------------------------------------------------------------------------------
  // input files
  // ------------------------------------------------------------------------------------------------
  function sizeOf(f) {
    try {
      if (f.geom === 'polygon') {
        let a = 0;
        for (const rings of f.parts) {
          const p0 = rings[0][0], fr = E.localFrame(p0[0], p0[1]);
          rings.forEach((r, i) => { const v = Math.abs(E.ringArea(r.map(p => fr.fwd(p[0], p[1])))); a += i ? -v : v; });
        }
        return a;
      }
      if (f.geom === 'line') {
        let L = 0;
        for (const line of f.parts) { const fr = E.localFrame(line[0][0], line[0][1]); L += E.lineLength(line.map(p => fr.fwd(p[0], p[1]))); }
        return L;
      }
    } catch (e) { /* shown as a problem */ }
    return 0;
  }

  function loadSources(res) {
    for (const e of res.errors || []) toast(e, 'err');
    if (!res.sources || !res.sources.length) return;
    S.gen++;
    S.sources = res.sources;
    S.features = [];
    S.pins = [];
    S.undo = []; S.redo = []; S.follow = null;
    S.plan = null; S.sel = null; S.selPoint = null; S.selFeature = null; S.lines = null;
    S.segSearch = ''; S.ptSearch = ''; $('segSearch').value = ''; $('ptSearch').value = '';
    S.measure = []; S.measureCur = null;
    worker.postMessage({ reset: true });
    const saved = (S.settings.files || {})[fileKey()] || {};
    res.sources.forEach((src, si) => {
      for (const f of src.features) {
        const key = si + ':' + f.index;
        const usable = (f.geom === 'polygon' || f.geom === 'line') && !f.problem && f.parts && f.parts.length > 0;
        S.features.push({
          ...f, id: S.gen + '.' + key, src: si, usable,
          include: usable && !(saved.exclude || []).includes(key),
          angle: (saved.angles || {})[key] ?? '', size: sizeOf(f),
        });
      }
    });
    S.pins = Array.isArray(saved.pins) ? structuredClone(saved.pins) : [];
    S.reviewed = saved.reviewed && typeof saved.reviewed === 'object' ? structuredClone(saved.reviewed) : {};
    updateUndo();
    const first = S.sources[0];
    const cleanStem = n => String(n || 'plan').replace(/:\s*[^:]+$/, '').replace(/\.[^.]+$/, '').trim() || 'plan';
    const dir = first.path ? first.path.replace(/[\\/][^\\/]*$/, '') : '';
    let stem = cleanStem(first.name);
    let outDir = dir;
    if (S.sources.length > 1 && dir) {
      const segsDir = dir.split(/[\\/]+/).filter(Boolean);
      const lastDir = segsDir[segsDir.length - 1] || '';
      const genericDir = /^(areas?|araes?|kmls?|kmzs?|shps?|aois?|polygons?|blocks?|inputs?)$/i.test(lastDir);
      const parentName = genericDir && segsDir.length >= 2 ? segsDir[segsDir.length - 2] : lastDir;
      const cleaned = parentName.replace(/\s*-\s*flight\s*plan$/i, '').trim();
      if (cleaned) {
        stem = cleaned;
        if (genericDir && segsDir.length >= 2) outDir = dir.replace(/[\\/][^\\/]*$/, '');
      }
    }
    S.name = saved.name || stem;
    S.folderSet = !!saved.folder;
    S.folder = saved.folder || (outDir ? (/\bflight\s*plan$/i.test(outDir) ? outDir : `${outDir}\\${stem} - Flight plan`) : (S.settings.lastFolder || ''));
    $('exResult').hidden = true;
    projectFeatures();
    renderSources();
    refreshParamState();
    renderExport();
    fitView();
    schedule(0);
    const n = S.features.filter(f => f.usable).length;
    if (!n) toast('The file holds no areas or routes to plan.', 'err');
  }

  async function openFiles(paths, projected) {
    try {
      const res = await api('/api/open', { paths: paths || null, projected: projected || S.settings.projected || 'EPSG:3440' });
      if (res.cancelled) return;
      S.droppedFiles = null;
      loadSources(res);
    } catch (e) { toast(e.message, 'err'); }
  }

  function renderSources() {
    const list = $('aoiList');
    list.innerHTML = '';
    const has = S.features.length > 0;
    $('aoiEmpty').hidden = has;
    $('aoiAll').hidden = S.features.filter(f => f.usable).length < 2;
    $('aoiClear').hidden = !has;
    $('empty').hidden = has;
    const chip = $('fileChip');
    chip.hidden = !has;
    chip.textContent = S.sources.map(s => s.name).join(', ');
    chip.title = S.sources.map(s => `${s.path || s.name}\n${s.format}, ${s.crs}`).join('\n\n');
    for (const f of S.features) {
      const cb = h('input', { type: 'checkbox', 'aria-label': 'Include ' + (f.name || 'feature'), disabled: !f.usable });
      cb.checked = f.include;
      cb.addEventListener('change', () => { f.include = cb.checked; row.classList.toggle('off', !f.include); refreshParamState(); saveSettings(); schedule(0); requestDraw(); });
      const kind = f.geom === 'line' ? 'route' : f.geom === 'point' ? 'point' : '';
      const size = !f.usable ? (f.problem || (f.geom === 'point' ? 'not planned' : '')) : f.geom === 'line' ? fmt(f.size / 1000, 2) + ' km' : km2(f.size) + ' km²';
      const az = h('input', { type: 'text', class: 'az', placeholder: 'auto', title: 'Cut direction for this area only (azimuth, 0–180°). Empty: the general setting.', disabled: !f.usable || f.geom === 'line', value: f.angle });
      az.addEventListener('input', () => {
        const t = az.value.trim(), v = Number(t);
        const ok = t === '' || (Number.isFinite(v) && v >= 0 && v <= 180);
        az.classList.toggle('bad', !ok);
        if (ok && t !== String(f.angle)) { f.angle = t === '' ? '' : v; saveSettings(); schedule(120); }
      });
      const row = h('div', { class: 'aoi' + (f.include ? '' : ' off') + (f.usable ? '' : ' bad') + (S.selFeature === f.id ? ' sel' : ''), 'data-id': f.id },
        cb, h('span', { class: 'nm', title: f.name || '' }, f.name || `Feature ${f.index}`, kind ? h('small', null, kind) : null, h('small', { class: 'rg' })),
        h('span', { class: 'ar' }, size), az);
      row.querySelector('.nm').addEventListener('click', () => { S.selFeature = f.id; markFeature(); fitTo(featureBox(f)); });
      list.append(row);
    }
    const notes = [];
    for (const s of S.sources) {
      for (const n of s.notes || []) {
        const [lv, t] = Array.isArray(n) ? n : ['info', n];
        notes.push(lv === 'warning' ? `<span style="color:var(--warn-ink)">${esc(t)}</span>` : esc(t));
      }
      if (s.format === 'CSV' && (s.path || S.droppedFiles) && s.crsCode !== 'EPSG:4326') {
        notes.push(`Coordinates read as <select id="csvCrs">${[['EPSG:3440', 'PSD93 / UTM 40N'], ['EPSG:3439', 'PSD93 / UTM 39N'], ['EPSG:32640', 'WGS 84 / UTM 40N'], ['EPSG:32639', 'WGS 84 / UTM 39N']]
          .map(([v, t]) => `<option value="${v}"${v === s.crsCode ? ' selected' : ''}>${t}</option>`).join('')}</select>`);
      }
    }
    $('srcNotes').innerHTML = notes.join('<br>');
    const csv = $('csvCrs');
    if (csv) csv.addEventListener('change', async () => {
      S.settings.projected = csv.value;
      api('/api/settings', { projected: csv.value }).catch(() => {});
      const paths = S.sources.map(s => s.path).filter(Boolean);
      if (paths.length) openFiles(paths, csv.value);
      else if (S.droppedFiles) {
        try { loadSources(await api('/api/read', { files: S.droppedFiles, projected: csv.value })); }
        catch (err) { toast(err.message, 'err'); }
      }
    });
  }
  /* a regularised area says how much its outline grew */
  function markRegular() {
    const reg = S.plan ? S.plan.regular || [] : [];
    $('aoiList').querySelectorAll('.aoi').forEach(row => {
      const mine = reg.filter(r => r.fid === row.dataset.id), el = row.querySelector('.rg');
      if (!el) return;
      const add = mine.reduce((s, r) => s + r.added, 0), of = mine.reduce((s, r) => s + r.of, 0);
      el.textContent = mine.length ? `+${fmt(100 * add / Math.max(1, of), add < 0.01 * of ? 1 : 0)}%` : '';
      el.title = mine.length ? `Regularised (${mine.map(r => r.how).join(', ')}): the outline moved outwards, adding ${km2(add)} km². Nothing of the area is left out.` : '';
    });
  }
  function markFeature() { $('aoiList').querySelectorAll('.aoi').forEach(r => r.classList.toggle('sel', r.dataset.id === S.selFeature)); requestDraw(); }
  $('aoiAll').addEventListener('click', e => {
    const b = e.target.closest('button');
    if (!b) return;
    for (const f of S.features) if (f.usable) f.include = b.dataset.v === 'all';
    renderSources(); refreshParamState(); saveSettings(); schedule(0); requestDraw();
  });
  function clearSources() {
    clearTimeout(schedTimer);
    S.gen++;
    S.sources = [];
    S.features = [];
    S.droppedFiles = null;
    S.pins = [];
    S.reviewed = {};
    S.undo = []; S.redo = []; S.follow = null;
    S.sel = null; S.selPoint = null; S.selFeature = null; S.lines = null;
    S.measure = []; S.measureCur = null;
    S.name = ''; S.folder = ''; S.folderSet = false;
    S.segSearch = ''; S.ptSearch = ''; $('segSearch').value = ''; $('ptSearch').value = '';
    $('exResult').hidden = true;
    worker.postMessage({ reset: true });
    projectFeatures();
    setPlan(null);
    renderSources();
    refreshParamState();
    renderExport();
    updateUndo();
    requestDraw();
  }
  $('aoiClear').addEventListener('click', clearSources);

  // ------------------------------------------------------------------------------------------------
  // planning (in the worker)
  // ------------------------------------------------------------------------------------------------
  const worker = new Worker('/web/worker.js');
  let jobId = 0, busy = false, pending = false, schedTimer = 0, firstPlan = true;
  function schedule(delay = 150) { clearTimeout(schedTimer); schedTimer = setTimeout(run, delay); }
  function run() {
    if (busy) { pending = true; return; }
    const feats = S.features.filter(f => f.include);
    if (!feats.length) { setPlan(null); return; }
    busy = true; pending = false;
    setBusy(true);
    worker.postMessage({
      id: ++jobId, q: S.params, pins: S.pins,
      features: feats.map(f => ({ id: f.id, name: f.name, index: f.index, geom: f.geom, parts: f.parts, include: true, angle: f.angle === '' ? null : +f.angle })),
    });
  }
  worker.onmessage = e => {
    const m = e.data;
    if (m.progress != null) { $('progress').firstElementChild.style.width = (m.progress * 100).toFixed(1) + '%'; return; }
    if (m.id !== jobId) return;
    busy = false;
    if (m.error) { console.error(m.error); toast('The plan could not be made: ' + m.error.split('\n')[0], 'err'); }
    else setPlan(m.plan);
    if (pending) run(); else setBusy(false);
  };
  worker.onerror = e => { busy = false; pending = false; setBusy(false); toast('The planning engine stopped: ' + (e.message || 'unknown error'), 'err'); };
  let busyTimer = 0;
  function setBusy(on) {
    clearTimeout(busyTimer);
    if (on) busyTimer = setTimeout(() => { $('busy').hidden = false; $('progress').classList.add('on'); }, 250);
    else { $('busy').hidden = true; $('progress').classList.remove('on'); $('progress').firstElementChild.style.width = '0'; }
  }

  // ------------------------------------------------------------------------------------------------
  // the plan
  // ------------------------------------------------------------------------------------------------
  let G = null;           // projected plan geometry for the map
  function setPlan(P) {
    const selName = S.sel != null && S.plan ? (S.plan.segments[S.sel] || {}).name : null;
    const old = S.selPoint;
    S.plan = P;
    S.lines = null;
    S.sel = null; S.selPoint = null;
    if (P) {
      colour(P);
      if (selName) { const s = P.segments.find(x => x.name === selName); if (s) S.sel = s.id; }
    }
    projectPlan();
    if (P) {
      // the selected point stays selected: one placed by hand by its pin, an automatic one by its name
      const pin = S.follow || (old && old.pin);
      if (old && old.xpin) S.selPoint = G.xs.map(x => x.p).find(p => p.pin === old.pin) || null;
      else if (pin) S.selPoint = allPoints().find(p => p.pin === pin) || null;
      if (!S.selPoint && old && !old.xpin && !S.follow) S.selPoint = allPoints().find(p => p.name === old.name && p.kind === old.kind) || null;
      S.follow = null;
      // points placed by hand outside every included area: say so once, not on every re-plan
      const unused = (P.unusedPins || []).join(',');
      if (unused && unused !== S.lastUnused) for (const w of P.warnings.filter(w => /left out/.test(w))) toast(w, 'err');
      S.lastUnused = unused;
    }
    S.ovCache = null;
    if (P && P.segments && P.segments.length) {
      const mid = llMid();
      populateCrsSelects(mid[0], mid[1]);
    }
    renderStats();
    renderSegTable();
    renderPoints();
    renderExport();
    renderLegend();
    renderPtCard();
    markRegular();
    updateUndo();
    $('exportBtn').disabled = !P || !P.segments.length;
    $('addGcpBtn').disabled = $('addQcBtn').disabled = !P;
    if (!P && S.mode) setMode(null);
    requestDraw();
  }
  const allPoints = () => S.plan ? S.plan.points.concat(S.plan.bases) : [];
  const ptKey = p => p.pin ? 'pin:' + p.pin : p.kind + ':' + p.name;
  const ptByKey = k => allPoints().concat(G ? G.xs.map(x => x.p).concat(G.unused.map(x => x.p)) : []).find(p => ptKey(p) === k) || null;
  const segNames = p => p.segs.map(i => (S.plan.segments[i] || {}).name).filter(Boolean);

  /* adjacent segments (their flight polygons overlap or touch) get different colours */
  function colour(P) {
    const segs = P.segments, n = segs.length;
    const bb = segs.map(s => { let a = Infinity, b = Infinity, c = -Infinity, d = -Infinity; for (const p of s.fly[0]) { a = Math.min(a, p[0]); b = Math.min(b, p[1]); c = Math.max(c, p[0]); d = Math.max(d, p[1]); } return [a, b, c, d]; });
    const nb = segs.map(() => []);
    const eps = 2e-5;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) {
      const A = bb[i], B = bb[j];
      if (A[0] - eps > B[2] || B[0] - eps > A[2] || A[1] - eps > B[3] || B[1] - eps > A[3]) continue;
      nb[i].push(j); nb[j].push(i);
    }
    const use = PALETTE.map(() => 0), col = new Array(n).fill(-1);
    const order = segs.map((_, i) => i).sort((a, b) => nb[b].length - nb[a].length || a - b);
    for (const i of order) {
      const taken = new Set(nb[i].map(j => col[j]).filter(c => c >= 0));
      let best = -1;
      for (let c = 0; c < PALETTE.length; c++) if (!taken.has(c) && (best < 0 || use[c] < use[best])) best = c;
      if (best < 0) best = use.indexOf(Math.min(...use));
      col[i] = best; use[best]++;
    }
    segs.forEach((s, i) => { s.color = PALETTE[col[i]]; });
  }

  function renderStats() {
    const P = S.plan, el = $('stats');
    el.innerHTML = '';
    if (!P) return;
    const st = P.stats;
    const flagged = P.segments.filter(s => segFlag(s));
    const errs = P.segments.filter(s => segFlag(s) === 'err').length;
    const add = (v, label, cls, title, click) => {
      const b = h(click ? 'button' : 'span', { class: 'stat ' + (cls || ''), title: title || '' }, h('b', null, v), label);
      if (click) b.addEventListener('click', click);
      el.append(b);
    };
    add(st.segments, st.segments === 1 ? 'segment' : 'segments', '', `${st.areas} area${st.areas === 1 ? '' : 's'}${st.routes ? `, ${st.routes} route${st.routes === 1 ? '' : 's'}` : ''}`);
    add(fmt(st.area / 1e6, st.area < 1e8 ? 2 : 1), 'km²', '', st.regAdded ? `Regularising added ${km2(st.regAdded)} km² to the outlines` : `Area of interest covered. The segments with their overlap: ${km2(st.flyArea)} km²`);
    add(st.gcp, 'GCP');
    add(st.qc, 'QC');
    add(hm(st.minutes).replace(' min', ''), st.minutes >= 60 ? 'flight' : 'min flight', '', 'Estimated flying time of all segments together (the sum of the per-segment estimates)');
    if (flagged.length) add(flagged.length, 'to check', errs ? 'err' : 'warn', 'Segments with a problem: click to go through them', () => {
      const cur = flagged.findIndex(s => s.id === S.sel);
      setTab('segments');
      selectSegment(flagged[(cur + 1) % flagged.length].id, true, true);
    });
    else add('✓', 'checks', 'ok', 'Every segment meets the settings');
  }

  // ---- segments: table, filters and the review ----
  const segFlag = s => s.flags.some(f => f[0] === 'err') ? 'err' : s.flags.some(f => f[0] === 'warn') ? 'warn' : '';
  const isReviewed = s => S.reviewed[s.name] != null && Math.abs(S.reviewed[s.name] - Math.round(s.area)) <= 1;
  function editedSegs() {
    const set = new Set();
    if (!S.plan) return set;
    for (const p of S.plan.points) if (p.pinned) p.segs.forEach(i => set.add(i));
    if (G) for (const x of G.xs) x.p.segs.forEach(i => set.add(i));
    return set;
  }
  function segList() {
    const P = S.plan, f = S.ui.segFilter;
    if (!P) return [];
    const q = (S.segSearch || '').trim().toLowerCase();
    let list = P.segments.filter(s => (f === 'check' ? !!segFlag(s) : f === 'open' ? !isReviewed(s) : f === 'edited' ? S.edited.has(s.id) : true)
      && (!q || s.name.toLowerCase().includes(q) || (s.station || '').toLowerCase().includes(q)));
    const { key, dir } = S.segSort;
    if (key !== 'id' || dir !== 1) {
      const rank = s => (segFlag(s) === 'err' ? 2 : segFlag(s) === 'warn' ? 1 : 0) - (isReviewed(s) ? 0.5 : 0);
      list = list.slice().sort((a, b) => {
        if (key === 'name') return dir * a.name.localeCompare(b.name, undefined, { numeric: true });
        if (key === 'area') return dir * (a.flyArea - b.flyArea) || a.id - b.id;
        if (key === 'min') return dir * (a.est.minutes - b.est.minutes) || a.id - b.id;
        if (key === 'status') return dir * (rank(a) - rank(b)) || a.id - b.id;
        return dir * (a.id - b.id);
      });
    }
    return list;
  }
  function updateFilterBadges() {
    const P = S.plan;
    const nCheck = P ? P.segments.filter(s => !!segFlag(s)).length : 0;
    const nEdit = S.edited.size;
    const setBtn = (id, v, label, n) => {
      const b = $(id).querySelector(`button[data-v="${v}"]`);
      if (b) b.innerHTML = esc(label) + (n > 0 ? `<span class="cnt">${n}</span>` : '');
    };
    setBtn('segFilter', 'check', 'To check', nCheck);
    setBtn('segFilter', 'edited', 'Edited', nEdit);
  }
  function statusIcon(s) {
    const lv = segFlag(s);
    return (lv ? `<svg class="fl ${lv}"><use href="#i-warn"/></svg>` : '') + (isReviewed(s) ? '<svg class="fl ok" aria-label="reviewed"><use href="#i-check"/></svg>' : '');
  }
  function renderReviewBar() {
    const P = S.plan, el = $('rvProg');
    const n = P ? P.segments.length : 0, k = P ? P.segments.filter(isReviewed).length : 0;
    el.hidden = !n;
    el.firstElementChild.textContent = `${k} / ${n} reviewed`;
    el.querySelector('b').style.width = n ? (100 * k / n).toFixed(1) + '%' : '0';
    el.classList.toggle('done', n > 0 && k === n);
  }
  function renderSegTable() {
    const P = S.plan, t = $('segTable');
    const tb = t.tBodies[0];
    S.edited = editedSegs();
    updateFilterBadges();
    renderReviewBar();
    $('segFilter').hidden = !P || !P.segments.length;
    $('segSearchBar').hidden = !P || P.segments.length < 8;
    if (!P || !P.segments.length) {
      t.tHead.innerHTML = '';
      tb.innerHTML = `<tr><td colspan="4" class="empty-tab">${S.features.length ? 'Tick an area to plan.' : 'Open an area of interest to see its segments here.'}</td></tr>`;
      if (t.tFoot) t.tFoot.remove();
      $('segDetail').innerHTML = '';
      return;
    }
    const arrow = k => S.segSort.key === k ? `<span class="sa">${S.segSort.dir > 0 ? '▲' : '▼'}</span>` : '';
    t.tHead.innerHTML = `<tr><th class="sort" data-s="name" title="Sort by name">Segment${arrow('name')}</th>` +
      `<th class="sort" data-s="area" title="Area of the segment as flown, with the overlap (click to sort)">km²${arrow('area')}</th>` +
      `<th class="sort" data-s="min" title="Estimated flying time (click to sort)">min${arrow('min')}</th>` +
      `<th class="sort" data-s="status" title="Problems and review (click to sort)">${arrow('status')}</th></tr>`;
    const list = segList();
    const none = S.segSearch.trim() ? 'No segment matches that search.' : ({ check: 'No segment has a problem.', open: 'Every segment is marked as reviewed.', edited: 'No points were moved, added or removed by hand.' }[S.ui.segFilter] || '');
    tb.innerHTML = list.map(s => `<tr data-id="${s.id}"${s.id === S.sel ? ' class="sel"' : ''}><td><i class="sw" style="background:${s.color}"></i>${esc(s.name)}` +
      `${S.edited.has(s.id) ? '<span class="pin" title="Points edited by hand">●</span>' : ''}</td>` +
      `<td>${fmt(s.flyArea / 1e6, 3)}</td><td>${fmt(s.est.minutes, 0)}</td><td class="st">${statusIcon(s)}</td></tr>`).join('') || `<tr><td colspan="4" class="empty-tab">${none}</td></tr>`;
    let tf = t.tFoot;
    if (!tf) tf = t.createTFoot();
    const st = P.stats;
    const filtered = list.length < st.segments;
    const sumFly = filtered ? list.reduce((a, s) => a + s.flyArea, 0) : st.flyArea;
    const sumMin = filtered ? list.reduce((a, s) => a + s.est.minutes, 0) : st.minutes;
    tf.innerHTML = `<tr><td>${filtered ? `${list.length} of ${st.segments}` : st.segments} segments</td><td title="Sum of the segments with their overlap (overlaps counted twice)">${fmt(sumFly / 1e6, 2)}</td><td>${fmt(sumMin, 0)}</td><td></td></tr>`;
    renderDetail();
  }
  $('segTable').addEventListener('click', e => {
    const th = e.target.closest('thead th.sort[data-s]');
    if (th) {
      const k = th.dataset.s;
      if (S.segSort.key === k) {
        if (S.segSort.dir === 1) S.segSort.dir = -1;
        else { S.segSort.key = 'id'; S.segSort.dir = 1; }
      } else S.segSort = { key: k, dir: k === 'area' || k === 'min' || k === 'status' ? -1 : 1 };
      renderSegTable();
      return;
    }
    const tr = e.target.closest('tbody tr[data-id]');
    if (tr) selectSegment(+tr.dataset.id, true);
  });
  $('segSearch').addEventListener('input', () => { S.segSearch = $('segSearch').value; renderSegTable(); });
  $('segFilter').addEventListener('click', e => {
    const b = e.target.closest('button');
    if (!b) return;
    S.ui.segFilter = b.dataset.v; pressSeg('segFilter', S.ui.segFilter); renderSegTable(); saveSettings();
  });

  function renderDetail() {
    const P = S.plan, el = $('segDetail');
    const s = P && S.sel != null ? P.segments[S.sel] : null;
    if (!s) {
      el.classList.remove('rv');
      if (!P || !P.segments.length) { el.innerHTML = ''; return; }
      const left = P.segments.length - P.segments.filter(isReviewed).length;
      el.innerHTML = `<div class="rv-start"><div class="cap">Click a segment on the map or in the table, or go through them one by one: ` +
        `<kbd>]</kbd> next, <kbd>[</kbd> back, <kbd>R</kbd> mark reviewed and go on.</div>` +
        `<button class="btn sm primary" type="button" data-act="start"${left ? '' : ' disabled'}><svg><use href="#i-review"/></svg>${left === P.segments.length ? 'Start the review' : left ? `Review the next (${left} left)` : 'All reviewed'}</button></div>` +
        (P.warnings.length ? `<ul class="flags">${P.warnings.map(w => `<li class="warn">${esc(w)}</li>`).join('')}</ul>` : '');
      return;
    }
    el.classList.add('rv');
    const list = segList(), pos = list.findIndex(x => x.id === s.id);
    const cell = (k, v, span, tip) => `<div${span ? ` style="grid-column:span ${span}"` : ''}>${k}<b title="${esc(tip || v)}">${v}</b></div>`;
    const rev = isReviewed(s);
    // the segment's points: GCPs, then QC, then the base; then the automatic points removed by hand
    const order = { gcp: 0, qc: 1, base: 2 };
    const pts = allPoints().filter(p => p.segs.includes(s.id)).sort((a, b) => order[a.kind] - order[b.kind] || a.name.localeCompare(b.name));
    const xs = G ? G.xs.filter(x => x.p.segs.includes(s.id)).map(x => x.p) : [];
    const crs = E.outputCrs(gridKey(S.ui.ptCrs), s.core[0][0][0], s.core[0][0][1]);
    const row = p => {
      const xy = crs.fwd(p.lon, p.lat), sl = S.selPoint && ptKey(S.selPoint) === ptKey(p);
      const tags = [];
      if (p.pinned && !p.xpin) tags.push('<span class="tag pin">by hand</span>');
      let acts = '';
      if (p.xpin) acts = `<button class="btn sm ghost" data-act="restore" title="Put the automatic point back">Restore</button>`;
      else if (p.kind !== 'base') {
        acts = `<button class="btn icon sm ghost" data-act="swap" title="Make it a ${p.kind === 'gcp' ? 'QC' : 'GCP'} point"><svg><use href="#i-swap"/></svg></button>` +
          (p.pinned ? `<button class="btn icon sm ghost" data-act="auto" title="Back to automatic"><svg><use href="#i-auto"/></svg></button>` : '') +
          `<button class="btn icon sm ghost danger" data-act="del" title="Remove this point (Del)"><svg><use href="#i-trash"/></svg></button>`;
      }
      return `<div class="pl${sl ? ' sel' : ''}${p.xpin ? ' gone' : ''}" data-k="${esc(ptKey(p))}">${p.xpin ? SYM.x : symOf(p)}` +
        `<span class="pl-n"><b>${esc(p.name)}</b>${tags.join('')}</span>` +
        `<span class="pl-c mono" title="Easting / northing, ${esc(crs.label)}">${p.xpin ? '' : `${xy[0].toFixed(2)}<br>${xy[1].toFixed(2)}`}</span><span class="pl-a">${acts}</span></div>`;
    };
    el.innerHTML = `<div class="rv-head"><i class="sw" style="background:${s.color}"></i><h3>${esc(s.name)}</h3>${statusIcon(s)}<span class="sp"></span>
        <button class="btn icon sm ghost" type="button" data-act="prev" title="Previous segment ([)"><svg><use href="#i-prev"/></svg></button>
        <span class="rv-pos" title="Position in the list as filtered">${pos >= 0 ? pos + 1 : '–'} / ${list.length}</span>
        <button class="btn icon sm ghost" type="button" data-act="next" title="Next segment (])"><svg><use href="#i-chev"/></svg></button>
        <button class="btn icon sm ghost" type="button" data-act="close" title="Close (Esc)"><svg><use href="#i-x"/></svg></button></div>
      <div class="dgrid">
        ${cell('Area', fmt(s.flyArea / 1e6, 3) + ' km²', 0, `Flight area ${fmt(s.flyArea / 1e6, 4)} km² (core without overlap: ${fmt(s.area / 1e6, 4)} km²)`)}${cell('Size', `${fmt(s.dims[0])} × ${fmt(s.dims[1])} m`, 2)}${cell('Flight time', '≈ ' + hm(s.est.minutes))}
        ${cell(s.kind === 'corridor' ? 'Passes' : 'Lines', `${s.est.lines} · ${fmt(s.est.km, 0)} km`)}${cell('Photos', fmt(s.est.photos))}${cell('Cut / course', `${s.cutAz == null ? '–' : fmt(s.cutAz) + '°'} / ${fmt(s.est.course)}°`)}${cell('Base', s.station || '–')}
      </div>
      ${s.flags.length ? `<ul class="flags">${s.flags.map(([lv, t]) => `<li class="${lv}">${esc(t)}</li>`).join('')}</ul>` : ''}
      <div class="pl-h"><b>Control points</b><span class="k">${s.gcp} GCP · ${s.qc} QC${xs.length ? ` · ${xs.length} removed` : ''}</span><span class="sp"></span>
        <button class="btn sm" type="button" data-act="add-gcp" title="Add a GCP at the emptiest spot of this segment">${SYM.gcp}GCP</button>
        <button class="btn sm" type="button" data-act="add-qc" title="Add a QC point at the emptiest spot of this segment">${SYM.qc}QC</button></div>
      <div class="plist">${pts.concat(xs).map(row).join('') || '<div class="cap">No points.</div>'}</div>
      <div class="rv-foot"><button class="btn wide ${rev ? 'done' : 'primary'}" type="button" data-act="review" title="${rev ? 'Click to take the mark off' : 'Mark it and go to the next segment not yet reviewed (R)'}">` +
        `<svg><use href="#i-check"/></svg>${rev ? 'Reviewed' : 'Mark reviewed, next'}</button></div>`;
    const selRow = el.querySelector('.pl.sel');
    if (selRow) selRow.scrollIntoView({ block: 'nearest' });
  }
  $('segDetail').addEventListener('click', e => {
    const b = e.target.closest('[data-act]'), rowEl = e.target.closest('.pl[data-k]');
    const p = rowEl ? ptByKey(rowEl.dataset.k) : null;
    const s = S.plan && S.sel != null ? S.plan.segments[S.sel] : null;
    if (!b) { if (p) selectPoint(p, true); return; }
    const act = b.dataset.act;
    if (act === 'start') return step(1, true);
    if (act === 'prev' || act === 'next') return step(act === 'next' ? 1 : -1);
    if (act === 'close') return selectSegment(null);
    if (act === 'review' && s) return toggleReviewed(s);
    if ((act === 'add-gcp' || act === 'add-qc') && s) { const ll = bestSpot(s); if (ll) addPin(act.slice(4), ll); else toast('No free spot left in this segment.', 'err'); return; }
    if (!p) return;
    if (act === 'swap') convertPoint(p);
    else if (act === 'del') removePoint(p);
    else if (act === 'auto' || act === 'restore') backToAuto(p);
  });

  /* the next (dir 1) or previous (-1) segment in the filtered list; `open`: the next one not reviewed */
  function step(dir, open) {
    const P = S.plan;
    if (!P || !P.segments.length) return;
    let list = open ? P.segments.filter(s => !isReviewed(s)) : segList();
    if (!list.length) { if (open) { toast(`All ${P.segments.length} segments are reviewed.`, 'ok'); return; } list = P.segments; }
    const cur = S.sel;
    let next;
    if (cur == null) next = dir > 0 ? list[0] : list[list.length - 1];
    else next = (dir > 0 ? list.find(s => s.id > cur) : list.slice().reverse().find(s => s.id < cur)) || (dir > 0 ? list[0] : list[list.length - 1]);
    if (next) { if (S.ui.tab !== 'segments') setTab('segments'); selectSegment(next.id, true, true); }
  }
  function toggleReviewed(s, advance = true) {
    if (isReviewed(s)) delete S.reviewed[s.name];
    else S.reviewed[s.name] = Math.round(s.area);
    saveSettings();
    const done = isReviewed(s);
    renderSegTable();
    requestDraw();
    if (done) {
      if (S.plan.segments.every(isReviewed)) toast(`All ${S.plan.segments.length} segments are reviewed.`, 'ok');
      else if (advance) step(1, true);
    }
  }
  /* the emptiest spot of a segment for one more point: inside its cut, clear of the edge, farthest from its points */
  function bestSpot(s) {
    const c = centroidLL(s.core[0]), fr = E.localFrame(c[0], c[1]);
    const core = s.core.map(r => r.map(p => fr.fwd(p[0], p[1])));
    const have = allPoints().filter(p => p.kind !== 'base' && p.segs.includes(s.id)).map(p => fr.fwd(p.lon, p.lat));
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const p of core[0]) { x0 = Math.min(x0, p[0]); y0 = Math.min(y0, p[1]); x1 = Math.max(x1, p[0]); y1 = Math.max(y1, p[1]); }
    const area = Math.max(1, s.area), step = Math.max(3, Math.sqrt(area / 1500));
    const mr = E.minRect(core), W = Math.max(1, Math.min(mr.w, mr.h));
    const keep0 = Math.min(+S.params.inset || 0, 0.15 * W);
    for (const keep of keep0 > 0 ? [keep0, 0] : [0]) {
      let best = null, bs = -1;
      for (let y = y0 + step / 2; y < y1; y += step) for (let x = x0 + step / 2; x < x1; x += step) {
        const q = [x, y];
        if (!E.inPoly(q, core)) continue;
        const edge = E.boundaryDist(q, core);
        if (edge < keep) continue;
        let d = have.length ? Infinity : edge;
        for (const p of have) d = Math.min(d, Math.hypot(p[0] - x, p[1] - y));
        if (d > bs) { bs = d; best = q; }
      }
      if (best) return fr.inv(best[0], best[1]);
    }
    const p = E.interiorPoint(core);
    return p ? fr.inv(p[0], p[1]) : null;
  }
  function selectSegment(id, pan, zoom) {
    S.sel = id; S.lines = null;
    if (id != null && S.selPoint && !S.selPoint.segs.includes(id)) { S.selPoint = null; renderPtCard(); markPointRows(); }
    const tb = $('segTable').tBodies[0];
    tb.querySelectorAll('tr.sel').forEach(r => r.classList.remove('sel'));
    const tr = id == null ? null : tb.querySelector(`tr[data-id="${id}"]`);
    if (tr) { tr.classList.add('sel'); tr.scrollIntoView({ block: 'nearest' }); }
    renderDetail();
    if (pan && id != null && G && G.segs[id]) { if (zoom) fitTo(G.segs[id].bb, 80, 18); else ensureVisible(G.segs[id].bb); }
    requestDraw();
  }

  // ---- points table: latitude / longitude and easting / northing side by side ----
  function ptList() {
    const f = S.ui.ptFilter;
    let list = f === 'edited'
      ? allPoints().filter(p => p.pinned).concat(G ? G.unused.map(x => x.p).concat(G.xs.map(x => x.p)) : [])
      : allPoints().filter(p => f === 'all' || p.kind === f);
    const q = (S.ptSearch || '').trim().toLowerCase();
    if (q) list = list.filter(p => p.name.toLowerCase().includes(q) || segNames(p).some(n => n.toLowerCase().includes(q)));
    if (S.ptSort.key === 'name') list = list.slice().sort((a, b) => S.ptSort.dir * a.name.localeCompare(b.name, undefined, { numeric: true }));
    return list;
  }
  function renderPoints() {
    const P = S.plan, t = $('ptTable');
    $('ptSearchBar').hidden = !P || allPoints().length < 10;
    if (!P) { t.tHead.innerHTML = ''; t.tBodies[0].innerHTML = '<tr><td colspan="3" class="empty-tab">No points yet.</td></tr>'; return; }
    const mid = llMid(), crs = E.outputCrs(gridKey(S.ui.ptCrs), mid[0], mid[1]);
    const list = ptList();
    const pa = S.ptSort.key === 'name' ? `<span class="sa">${S.ptSort.dir > 0 ? '▲' : '▼'}</span>` : '';
    t.tHead.innerHTML = `<tr><th class="sort" data-s="name" title="Sort by point name">Point${pa}</th><th class="two">Lat / Lon<span class="k">WGS 84</span></th><th class="two">E / N<span class="k">${esc(crs.short)}</span></th></tr>`;
    t.tBodies[0].innerHTML = list.map(p => {
      const xy = crs.fwd(p.lon, p.lat), segs = segNames(p);
      const where = p.unused ? 'outside area (not used)' : p.kind === 'base' ? `${segs.length} segment${segs.length === 1 ? '' : 's'}` : segs.length > 2 ? `${segs.slice(0, 2).join(', ')} +${segs.length - 2}` : segs.join(', ');
      const sel = S.selPoint && ptKey(S.selPoint) === ptKey(p);
      return `<tr data-k="${esc(ptKey(p))}" class="${(sel ? 'sel ' : '') + (p.xpin || p.unused ? 'gone' : '')}"><td><span class="ty">${p.xpin ? SYM.x : symOf(p)}<span class="tn"><b>${esc(p.name)}</b>` +
        `${p.pinned && !p.xpin ? '<span class="pin" title="Placed by hand">●</span>' : ''}<small title="${esc(segs.join(', '))}">${esc(where || (p.xpin ? 'removed by hand' : ''))}</small></span></span></td>` +
        `<td class="mono st">${p.lat.toFixed(8)}<br>${p.lon.toFixed(8)}</td><td class="mono st">${xy[0].toFixed(3)}<br>${xy[1].toFixed(3)}</td></tr>`;
    }).join('') || `<tr><td colspan="3" class="empty-tab">${S.ptSearch.trim() ? 'No point matches that search.' : S.ui.ptFilter === 'edited' ? 'No points were moved, added or removed by hand.' : 'No points of this kind.'}</td></tr>`;
  }
  function llMid() {
    const pts = allPoints();
    if (pts.length) return [pts.reduce((s, p) => s + p.lon, 0) / pts.length, pts.reduce((s, p) => s + p.lat, 0) / pts.length];
    if (S.plan && S.plan.segments.length) return centroidLL(S.plan.segments[0].core[0]);
    return [57, 22];
  }
  function markPointRows() {
    const k = S.selPoint ? ptKey(S.selPoint) : null;
    $('ptTable').tBodies[0].querySelectorAll('tr[data-k]').forEach(r => r.classList.toggle('sel', r.dataset.k === k));
    $('segDetail').querySelectorAll('.pl[data-k]').forEach(r => r.classList.toggle('sel', r.dataset.k === k));
    const tr = k && $('ptTable').tBodies[0].querySelector(`tr[data-k="${CSS.escape(k)}"]`);
    if (tr) tr.scrollIntoView({ block: 'nearest' });
  }
  $('ptTable').addEventListener('click', e => {
    const th = e.target.closest('thead th.sort[data-s]');
    if (th) {
      if (S.ptSort.key === 'name') {
        if (S.ptSort.dir === 1) S.ptSort.dir = -1;
        else S.ptSort = { key: 'order', dir: 1 };
      } else S.ptSort = { key: 'name', dir: 1 };
      renderPoints();
      return;
    }
    const tr = e.target.closest('tbody tr[data-k]');
    if (!tr) return;
    const p = ptByKey(tr.dataset.k);
    if (p) selectPoint(p, true);
  });
  $('ptSearch').addEventListener('input', () => { S.ptSearch = $('ptSearch').value; renderPoints(); });
  function selectPoint(p, pan) {
    if (p !== S.selPoint) S.histTag = null;
    S.selPoint = p;
    markPointRows();
    renderPtCard();
    if (pan && p) { const m = merc(p.lon, p.lat); if (V.z < 16) V.z = 16; V.cx = m[0]; V.cy = m[1]; }
    requestDraw();
  }
  $('ptFilter').addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; S.ui.ptFilter = b.dataset.v; pressSeg('ptFilter', S.ui.ptFilter); renderPoints(); saveSettings(); });
  $('ptCrs').addEventListener('change', () => { S.ui.ptCrs = $('ptCrs').value; renderPoints(); renderDetail(); renderPtCard(); saveSettings(); });
  $('copyPts').addEventListener('click', async () => {
    if (!S.plan) return;
    const mid = llMid(), crs = E.outputCrs(gridKey(S.ui.ptCrs), mid[0], mid[1]);
    const list = ptList().filter(p => !p.xpin && !p.unused);
    const head = ['Name', 'Type', 'Latitude', 'Longitude', 'Easting', 'Northing', 'Grid', 'Segments'];
    const lines = [head.join('\t')].concat(list.map(p => {
      const xy = crs.fwd(p.lon, p.lat);
      return [p.name, KIND[p.kind], p.lat.toFixed(9), p.lon.toFixed(9), xy[0].toFixed(3), xy[1].toFixed(3), crs.label, segNames(p).join(' ')].join('\t');
    }));
    try { await navigator.clipboard.writeText(lines.join('\r\n')); toast(`Copied ${list.length} points: latitude / longitude and ${crs.label}.`, 'ok'); }
    catch (e) { toast('Could not copy to the clipboard.', 'err'); }
  });

  // ---- the selected point: a card on the map to read, type or nudge its position ----
  function renderPtCard() {
    const card = $('ptCard'), p = S.selPoint;
    if (!p || !S.plan) { card.hidden = true; card.innerHTML = ''; return; }
    const crs = E.outputCrs(gridKey(S.ui.ptCrs), p.lon, p.lat), xy = crs.fwd(p.lon, p.lat);
    const segs = segNames(p);
    const edit = (p.kind === 'gcp' || p.kind === 'qc') && !p.xpin;
    const tags = [];
    if (p.pinned && !p.xpin) tags.push('<span class="tag pin">by hand</span>');
    const where = p.xpin ? 'An automatic point was removed here; the plan keeps automatic points away from this spot.'
      : p.unused ? 'Outside every included area, so the plan leaves it out. Drag it into an area, or remove it.'
      : `${p.kind === 'base' || segs.length > 1 ? 'Serves' : 'In'} ${esc(segs.slice(0, 6).join(', '))}${segs.length > 6 ? ` +${segs.length - 6}` : ''}` +
        (p.kind === 'base' ? ` · range ${fmt(p.range / 1000, 1)} km, furthest corner ${fmt(p.radius / 1000, 2)} km` : '');
    const inp = (c, label, v) => `<label><span>${label}</span><input data-c="${c}" value="${v}" spellcheck="false"${edit ? '' : ' readonly'}></label>`;
    let btns = '';
    if (p.xpin) btns = '<button class="btn sm primary" data-act="restore"><svg><use href="#i-auto"/></svg>Restore the point</button>';
    else if (edit) {
      btns = `<button class="btn sm" data-act="swap"><svg><use href="#i-swap"/></svg>Make it ${p.kind === 'gcp' ? 'QC' : 'GCP'}</button>` +
        (p.pinned && !p.unused ? '<button class="btn sm" data-act="auto" title="Undo the hand placement"><svg><use href="#i-auto"/></svg>Automatic</button>' : '') +
        '<button class="btn sm danger" data-act="del" title="Remove (Del)"><svg><use href="#i-trash"/></svg>Remove</button>';
    }
    card.innerHTML = `<div class="pc-h">${p.xpin ? SYM.x : symOf(p)}<b>${esc(p.name)}</b>${tags.join('')}<span class="sp"></span>` +
      `<button class="btn icon sm ghost" data-act="copy" title="Copy lat, lon, E, N"><svg><use href="#i-copy"/></svg></button>` +
      `<button class="btn icon sm ghost" data-act="close" title="Close (Esc)"><svg><use href="#i-x"/></svg></button></div>` +
      `<div class="pc-sub">${where}</div>` +
      (p.xpin ? '' : `<div class="pc-grid">${inp('lat', 'Lat', p.lat.toFixed(8))}${inp('lon', 'Lon', p.lon.toFixed(8))}${inp('e', 'E', xy[0].toFixed(3))}${inp('n', 'N', xy[1].toFixed(3))}</div>` +
        `<div class="pc-note">WGS 84 · ${esc(crs.label)}${edit ? '<br>Type a value and press Enter. Arrow keys nudge 1 m, with Shift 10 m.' : ''}</div>`) +
      (btns ? `<div class="pc-btns">${btns}</div>` : '');
    card.hidden = false;
  }
  $('ptCard').addEventListener('click', e => {
    const b = e.target.closest('[data-act]'), p = S.selPoint;
    if (!b || !p) return;
    const act = b.dataset.act;
    if (act === 'close') selectPoint(null);
    else if (act === 'copy') copyCoords(p.lon, p.lat);
    else if (act === 'swap') convertPoint(p);
    else if (act === 'del') removePoint(p);
    else if (act === 'auto' || act === 'restore') backToAuto(p);
  });
  $('ptCard').addEventListener('input', e => { const inp = e.target.closest('input[data-c]'); if (inp) inp.classList.remove('bad'); });
  $('ptCard').addEventListener('keydown', e => {
    const inp = e.target.closest('input[data-c]'), p = S.selPoint;
    if (!inp || !p) return;
    if (e.key === 'Escape') { e.stopPropagation(); inp.blur(); renderPtCard(); return; }
    if (e.key !== 'Enter') return;
    const v = c => parseNum($('ptCard').querySelector(`input[data-c="${c}"]`).value);
    let ll;
    if (inp.dataset.c === 'lat' || inp.dataset.c === 'lon') ll = [v('lon'), v('lat')];
    else { const crs = E.outputCrs(gridKey(S.ui.ptCrs), p.lon, p.lat); ll = crs.inv(v('e'), v('n')); }
    if (!ll.every(Number.isFinite) || Math.abs(ll[1]) > 85 || Math.abs(ll[0]) > 180) { inp.classList.add('bad'); return; }
    const fr = E.localFrame(p.lon, p.lat), d = Math.hypot(...fr.fwd(ll[0], ll[1]));
    if (d > 20000) { inp.classList.add('bad'); toast(`That is ${fmt(d / 1000, 1)} km away; check the value.`, 'err'); return; }
    inp.blur();
    movePoint(p, ll);
  });

  // ---- export ----
  function updateExportInfo() {
    const P = S.plan, n = P ? P.segments.length : 0;
    if (!P) { $('exInfo').innerHTML = 'Open an area and make a plan first.'; return; }
    const wantSegs = !!S.export.outputs.segments;
    const otherCnt = Object.entries(S.export.outputs).filter(([k, v]) => k !== 'segments' && v).length;
    if (!wantSegs && !otherCnt) $('exInfo').innerHTML = 'Tick at least one output above.';
    else if (wantSegs && otherCnt) $('exInfo').innerHTML = `${n} segment file${n === 1 ? '' : 's'} go into <b>Segments for DJI Pilot 2</b> inside the folder; the other files sit next to it, each starting with the name above.`;
    else if (wantSegs) $('exInfo').innerHTML = `${n} segment file${n === 1 ? '' : 's'} go into <b>Segments for DJI Pilot 2</b> inside the folder.`;
    else $('exInfo').innerHTML = `Selected files are written directly into the folder, each starting with the name above.`;
  }
  function renderExport() {
    $('exFolder').value = S.folder;
    $('exName').value = S.name;
    $('exCrs').value = S.export.crs;
    $('exLayout').value = S.export.csvLayout;
    $('exOutputs').querySelectorAll('input').forEach(i => { i.checked = !!S.export.outputs[i.name]; });
    const P = S.plan;
    const n = P ? P.segments.length : 0;
    $('exGo').disabled = !n;
    updateExportInfo();
  }
  function buildExport() {
    $('exOutputs').append(...OUTPUTS.map(([k, t, d]) => h('label', null, h('input', { type: 'checkbox', name: k }), h('span', null, t, h('small', null, d)))));
    $('exOutputs').addEventListener('change', e => { S.export.outputs[e.target.name] = e.target.checked; updateExportInfo(); saveSettings(); });
    populateCrsSelects(57, 22);
    $('exCrs').addEventListener('change', () => { S.export.crs = $('exCrs').value; saveSettings(); });
    $('exLayout').addEventListener('change', () => { S.export.csvLayout = $('exLayout').value; saveSettings(); });
    $('exFolder').addEventListener('input', () => { S.folder = $('exFolder').value.trim(); S.folderSet = true; saveSettings(); });
    $('exName').addEventListener('input', () => { S.name = $('exName').value.trim(); saveSettings(); });
    $('exBrowse').addEventListener('click', async () => {
      try {
        const r = await api('/api/folder', { initial: S.folder });
        if (r.folder) { S.folder = r.folder.replace(/\//g, '\\'); S.folderSet = true; $('exFolder').value = S.folder; saveSettings(); }
      } catch (e) { toast(e.message, 'err'); }
    });
    $('exGo').addEventListener('click', () => doExport(false));
  }
  function exportPayload() {
    const P = S.plan;
    const multi = new Set();
    const cnt = new Map();
    for (const z of P.zones) { const k = z.fid + '/' + z.part; cnt.set(k, (cnt.get(k) || 0) + 1); }
    for (const [k, n] of cnt) if (n > 1) multi.add(k);
    const cam = (P.params && P.params.camera) || S.params.camera || 'p1_35';
    const wpmlAircraft = cam.startsWith('p1_') ? 'm350_p1' : (cam === 'm4e' ? 'm4e' : 'm3e');
    return {
      folder: S.folder, name: S.name || 'Flight plan', outputs: S.export.outputs, csvLayout: S.export.csvLayout, crs: gridKey(S.export.crs),
      wpml: { aircraft: wpmlAircraft, gimbalPitch: -90, finishAction: 'goHome' },
      segments: P.segments.map(s => ({ id: s.id, name: s.name, fly: s.fly, core: s.core, area: s.area, flyArea: s.flyArea, dims: s.dims, cutAz: s.cutAz,
        est: s.est, gcp: s.gcp, qc: s.qc, baseName: s.station || '', flags: s.flags, color: s.color.slice(1) })),
      points: P.points.map(p => ({ name: p.name, kind: p.kind, lon: p.lon, lat: p.lat, segs: p.segs, pinned: !!p.pinned }))
        .concat(P.bases.map(b => ({ name: b.name, kind: 'base', lon: b.lon, lat: b.lat, segs: b.segs, range: b.range }))),
      aoi: S.features.filter(f => f.include).map(f => ({ name: f.name || `Feature ${f.index}`, parts: f.geom === 'polygon' ? f.parts : [], lines: f.geom === 'line' ? f.parts : [] })),
      zones: P.zones.filter(z => multi.has(z.fid + '/' + z.part)).map(z => ({ poly: z.poly, az: z.az })),
      params: P.params, source: S.sources.map(s => s.path || s.name).join('; '),
    };
  }
  async function doExport(overwrite) {
    if (!S.plan || !S.plan.segments.length) return;
    if (!S.folder) { setTab('export'); toast('Choose a folder to write the plan to.', 'err'); $('exFolder').focus(); return; }
    if (!Object.values(S.export.outputs).some(Boolean)) { setTab('export'); toast('Tick at least one file to write.', 'err'); return; }
    const res = $('exResult');
    try {
      $('exGo').disabled = true;
      const r = await api('/api/export', { plan: exportPayload(), overwrite });
      if (r.exists) {
        const n = r.exists.length;
        const ok = await dialog(`<h2>Replace the earlier export?</h2><p>${n} file${n === 1 ? '' : 's'} with these names already exist in<br><code>${esc(r.folder)}</code></p>` +
          `<p class="muted" style="color:var(--muted)">${r.exists.slice(0, 6).map(esc).join('<br>')}${n > 6 ? `<br>… and ${n - 6} more` : ''}</p>`,
          [['Cancel', false, 'ghost'], ['Replace', true, 'primary']]);
        if (ok) return doExport(true);
        return;
      }
      setTab('export');
      res.hidden = false;
      res.className = 'ex-result';
      res.innerHTML = `Wrote ${r.written.length} files to<br><code>${esc(r.folder)}</code><br>`;
      res.append(h('button', { class: 'btn sm', onclick: () => api('/api/reveal', { path: r.folder }).catch(() => {}) }, 'Open the folder'));
      S.settings.lastFolder = r.folder;
      toast(`Exported ${S.plan.segments.length} segments and ${allPoints().length} points.`, 'ok');
    } catch (e) {
      setTab('export');
      res.hidden = false;
      res.className = 'ex-result err';
      res.textContent = 'The export failed: ' + e.message;
    } finally { $('exGo').disabled = !S.plan; }
  }

  function setTab(t) {
    S.ui.tab = t;
    pressSeg('tabSeg', t);
    for (const k of ['segments', 'points', 'export']) $('tab-' + k).hidden = k !== t;
    saveSettings();
  }
  function pressSeg(id, v) { $(id).querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.v === v))); }
  $('tabSeg').addEventListener('click', e => { const b = e.target.closest('button'); if (b) setTab(b.dataset.v); });

  // ------------------------------------------------------------------------------------------------
  // map
  // ------------------------------------------------------------------------------------------------
  const cv = $('map'), ctx = cv.getContext('2d');
  const V = { cx: 0.6582, cy: 0.4358, z: 6, w: 100, h: 100, dpr: 1 };
  const C_EARTH = 40075016.686;
  const scale = () => 256 * Math.pow(2, V.z);
  const merc = (lon, lat) => { const cl = Math.max(-85.051129, Math.min(85.051129, lat)); const s = Math.sin(cl * Math.PI / 180); return [(lon + 180) / 360, 0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)]; };
  const unmerc = (x, y) => [x * 360 - 180, Math.atan(Math.sinh(Math.PI * (1 - 2 * y))) * 180 / Math.PI];
  const fromPx = (x, y) => { const k = scale(); return [V.cx + (x - V.w / 2) / k, V.cy + (y - V.h / 2) / k]; };
  const toPx = m => { const k = scale(); return [(m[0] - V.cx) * k + V.w / 2, (m[1] - V.cy) * k + V.h / 2]; };
  const mpp = () => C_EARTH * Math.cos(unmerc(V.cx, V.cy)[1] * Math.PI / 180) / scale();
  let rafId = 0;
  function requestDraw() { if (!rafId) rafId = requestAnimationFrame(draw); }

  const projRings = rings => rings.map(r => r.map(p => merc(p[0], p[1])));
  const ringsBox = (polys, box = [Infinity, Infinity, -Infinity, -Infinity]) => {
    for (const rings of polys) for (const r of rings) for (const p of r) { box[0] = Math.min(box[0], p[0]); box[1] = Math.min(box[1], p[1]); box[2] = Math.max(box[2], p[0]); box[3] = Math.max(box[3], p[1]); }
    return box;
  };
  let GF = [];            // projected input features
  function projectFeatures() {
    GF = S.features.map(f => {
      const polys = f.geom === 'polygon' ? f.parts.map(projRings) : [];
      const lines = f.geom === 'line' ? f.parts.map(l => l.map(p => merc(p[0], p[1]))) : [];
      const pts = f.geom === 'point' ? f.parts.map(p => merc(p[0], p[1])) : [];
      const box = ringsBox(polys.concat(lines.map(l => [l]), pts.length ? [[pts]] : []));
      return { f, polys, lines, pts, box };
    });
  }
  const featureBox = f => (GF.find(g => g.f === f) || {}).box;
  function projectPlan() {
    const P = S.plan;
    if (!P) { G = null; return; }
    G = {
      segs: P.segments.map(s => {
        const fly = projRings(s.fly), core = projRings(s.core);
        let ctrLL = centroidLL(s.core[0]);
        if (!E.inPoly(ctrLL, s.core)) ctrLL = E.interiorPoint(s.core);
        return { s, fly, core, bb: ringsBox([fly]), cb: ringsBox([core]), ctr: merc(...ctrLL) };
      }),
      zones: [], pts: P.points.map(p => ({ p, m: merc(p.lon, p.lat) })),
      regular: (P.regular || []).map(r => { const poly = projRings(r.poly); return { r, poly, bb: ringsBox([poly]) }; }),
      bases: P.bases.map(b => ({ p: b, m: merc(b.lon, b.lat), r: b.range / (C_EARTH * Math.cos(b.lat * Math.PI / 180)) })),
    };
    const cnt = new Map();
    for (const z of P.zones) { const k = z.fid + '/' + z.part; cnt.set(k, (cnt.get(k) || 0) + 1); }
    // zone boundaries: the zone edges that are not on the area's own outline (the chords between zones)
    G.zones = P.zones.filter(z => cnt.get(z.fid + '/' + z.part) > 1).map(z => {
      const poly = projRings(z.poly), gf = GF.find(g => g.f.id === z.fid);
      const aoi = gf && gf.polys[z.part] ? gf.polys[z.part] : [];
      const tol = 2e-9;                                   // about 8 cm in Mercator units
      const onOutline = m => aoi.some(r => r.some((a, i) => segDist(m, a, r[(i + 1) % r.length]) < tol));
      const chords = [];
      for (const r of poly) for (let i = 0; i < r.length; i++) {
        const a = r[i], b = r[(i + 1) % r.length];
        if (!onOutline([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2])) chords.push([a, b]);
      }
      return { z, poly, chords };
    });
    // points placed by hand outside every included area: kept on the map, hollow, so they can be moved back or removed
    G.unused = (P.unusedPins || []).map(id => S.pins.find(p => p.id === id)).filter(Boolean)
      .map(pin => ({ p: { name: KIND[pin.kind] + ' (not used)', kind: pin.kind, lon: pin.lon, lat: pin.lat, segs: [], pinned: true, pin: pin.id, unused: true }, m: merc(pin.lon, pin.lat) }));
    // automatic points removed by hand: a small cross where each was, so it can be restored
    G.xs = S.pins.filter(p => p.kind === 'x').map(pin => {
      const m = merc(pin.lon, pin.lat), was = pin.was === 'qc' ? 'qc' : 'gcp';
      const segs = G.segs.filter(g => inPolyM(m, g.fly)).map(g => g.s.id);
      return { p: { name: 'Removed ' + KIND[was], kind: 'x', was, lon: pin.lon, lat: pin.lat, segs, pinned: true, pin: pin.id, xpin: true }, m };
    });
  }

  const centroidLL = r => { let x = 0, y = 0; for (const p of r) { x += p[0]; y += p[1]; } return [x / r.length, y / r.length]; };
  function segDist(p, a, b) {
    const dx = b[0] - a[0], dy = b[1] - a[1], L = dx * dx + dy * dy;
    const t = L ? Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L)) : 0;
    return Math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
  }

  // ---- tiles ----
  // Each basemap is one or more tile layers; a layer past its last zoom level is drawn enlarged.
  // Relief is Esri's World Hillshade multiplied over the imagery: the 2D version of the ArcGIS Earth look.
  const ESRI = s => ({ id: s, url: (z, x, y) => `https://server.arcgisonline.com/ArcGIS/rest/services/${s}/MapServer/tile/${z}/${y}/${x}` });
  const IMAGERY = { ...ESRI('World_Imagery'), max: 19 };
  const BASEMAPS = {
    imagery: { name: 'Imagery', layers: [IMAGERY], dim: 0.18, attrib: 'Imagery © Esri, Maxar, Earthstar Geographics' },
    relief: { name: 'Imagery + relief', layers: [IMAGERY, { ...ESRI('Elevation/World_Hillshade'), max: 16, blend: 'multiply', alpha: 0.55 }], dim: 0.1,
      attrib: 'Imagery © Esri, Maxar, Earthstar Geographics · Hillshade © Esri, USGS, NGA, NASA, CGIAR' },
    topo: { name: 'Topographic', layers: [{ ...ESRI('World_Topo_Map'), max: 19 }], dim: 0.06, attrib: '© Esri, HERE, Garmin, USGS, NGA, OpenStreetMap contributors' },
    otm: { name: 'OpenTopoMap', layers: [{ id: 'otm', url: (z, x, y) => `https://tile.opentopomap.org/${z}/${x}/${y}.png`, max: 17 }], dim: 0.06,
      attrib: 'Map © OpenTopoMap (CC-BY-SA) · data © OpenStreetMap contributors, SRTM' },
    streets: { name: 'Streets', layers: [{ id: 'osm', url: (z, x, y) => `https://tile.openstreetmap.org/${z}/${x}/${y}.png`, max: 19 }], dim: 0.08, attrib: '© OpenStreetMap contributors' },
    none: { name: 'None', layers: [], attrib: '' },
  };
  const tiles = new Map();
  function tile(ly, z, x, y) {
    const key = ly.id + '/' + z + '/' + x + '/' + y;
    let t = tiles.get(key);
    if (t) { t.used = performance.now(); return t; }
    t = { img: new Image(), ok: false, fail: false, used: performance.now() };
    t.img.decoding = 'async';
    t.img.referrerPolicy = 'no-referrer';
    t.img.onload = () => { t.ok = true; requestDraw(); };
    t.img.onerror = () => { t.fail = true; };
    t.img.src = ly.url(z, x, y);
    tiles.set(key, t);
    if (tiles.size > 700) {
      const old = [...tiles.entries()].sort((a, b) => a[1].used - b[1].used).slice(0, 200);
      for (const [k] of old) tiles.delete(k);
    }
    return t;
  }
  function drawTiles(ly) {
    const zi = Math.max(0, Math.min(ly.max, Math.round(V.z)));
    const n = 1 << zi, ts = scale() / n;
    const a = fromPx(0, 0), b = fromPx(V.w, V.h);
    const x0 = Math.floor(a[0] * n), x1 = Math.floor(b[0] * n), y0 = Math.max(0, Math.floor(a[1] * n)), y1 = Math.min(n - 1, Math.floor(b[1] * n));
    for (let ty = y0; ty <= y1; ty++) for (let tx = x0; tx <= x1; tx++) {
      const wx = ((tx % n) + n) % n;
      const [px, py] = toPx([tx / n, ty / n]);
      const t = tile(ly, zi, wx, ty);
      if (t.ok) { ctx.drawImage(t.img, px, py, ts + 0.5, ts + 0.5); continue; }
      for (let d = 1; d <= 6 && zi - d >= 0; d++) {         // a coarser tile while this one loads
        const k = ly.id + '/' + (zi - d) + '/' + (wx >> d) + '/' + (ty >> d);
        const p = tiles.get(k);
        if (p && p.ok) {
          const sz = 256 >> d, sx = (wx - ((wx >> d) << d)) * sz, sy = (ty - ((ty >> d) << d)) * sz;
          ctx.drawImage(p.img, sx, sy, sz, sz, px, py, ts + 0.5, ts + 0.5);
          break;
        }
      }
    }
  }

  // ---- drawing ----
  let CSSV = {};
  function readCss() { const cs = getComputedStyle(document.documentElement); for (const k of ['--map-ground', '--map-grid', '--text', '--accent']) CSSV[k] = cs.getPropertyValue(k).trim(); }
  function path(rings) {
    const k = scale(), ox = V.w / 2 - V.cx * k, oy = V.h / 2 - V.cy * k;
    for (const r of rings) {
      if (!r.length) continue;
      ctx.moveTo(r[0][0] * k + ox, r[0][1] * k + oy);
      for (let i = 1; i < r.length; i++) ctx.lineTo(r[i][0] * k + ox, r[i][1] * k + oy);
      ctx.closePath();
    }
  }
  function linePath(l) {
    const k = scale(), ox = V.w / 2 - V.cx * k, oy = V.h / 2 - V.cy * k;
    ctx.moveTo(l[0][0] * k + ox, l[0][1] * k + oy);
    for (let i = 1; i < l.length; i++) ctx.lineTo(l[i][0] * k + ox, l[i][1] * k + oy);
  }
  const inView = (bb, pad = 0) => { const a = toPx([bb[0], bb[1]]), b = toPx([bb[2], bb[3]]); return b[0] >= -pad && a[0] <= V.w + pad && b[1] >= -pad && a[1] <= V.h + pad; };
  const alpha = (hex, a) => { const n = parseInt(hex.slice(1), 16); return `rgba(${n >> 16},${(n >> 8) & 255},${n & 255},${a})`; };
  let lightMap = false;    // light theme without a basemap: dark labels on a light halo
  function label(text, x, y, size = 11, weight = 600, color = '#fff') {
    ctx.font = `${weight} ${size}px Outfit, system-ui, sans-serif`;
    ctx.lineWidth = 3; ctx.lineJoin = 'round';
    ctx.strokeStyle = lightMap ? 'rgba(255,255,255,.9)' : 'rgba(0,0,0,.72)';
    ctx.strokeText(text, x, y);
    ctx.fillStyle = lightMap ? '#171a20' : color;
    ctx.fillText(text, x, y);
  }
  /* a point name in a small pill, with a bar of the point's colour */
  const PILL_FONT = '600 10.5px Outfit, system-ui, sans-serif';
  function pill(text, x, y, color, strong) {
    ctx.font = PILL_FONT;
    const w = ctx.measureText(text).width + 12, hh = 16;
    ctx.beginPath(); ctx.roundRect(x, y - hh / 2, w, hh, 5);
    ctx.fillStyle = lightMap ? 'rgba(255,255,255,.93)' : strong ? 'rgba(22,24,28,.94)' : 'rgba(16,17,19,.74)'; ctx.fill();
    if (strong) { ctx.lineWidth = 1; ctx.strokeStyle = CSSV['--accent'] || '#3e6ae1'; ctx.stroke(); }
    ctx.fillStyle = color; ctx.fillRect(x + 3, y - 4.5, 2, 9);
    ctx.fillStyle = lightMap ? '#171a20' : '#f4f4f5';
    ctx.fillText(text, x + 8, y + 0.5);
    return w;
  }
  const pillWidth = text => { ctx.font = PILL_FONT; return ctx.measureText(text).width + 12; };
  const IMG = {}, iconCache = new Map();
  for (const [k, src] of Object.entries(ICON)) { const im = new Image(); im.onload = () => { iconCache.clear(); requestDraw(); }; im.src = src; IMG[k] = im; }
  /* an icon of `s` CSS pixels, resized once (sharper than scaling the source every frame), with a soft shadow */
  function iconAt(kind, s) {
    const dpr = V.dpr, key = kind + '/' + s + '/' + dpr;
    let c = iconCache.get(key);
    if (c) return c;
    const im = IMG[kind];
    if (!im || !im.complete || !im.naturalWidth) return null;
    const pad = 3, w = Math.ceil((s + 2 * pad) * dpr);
    c = document.createElement('canvas'); c.width = c.height = w;
    const g = c.getContext('2d');
    g.imageSmoothingQuality = 'high';
    g.shadowColor = 'rgba(0,0,0,.6)'; g.shadowBlur = 3 * dpr; g.shadowOffsetY = 0.8 * dpr;
    g.drawImage(im, pad * dpr, pad * dpr, s * dpr, s * dpr);
    c.css = w / dpr;
    iconCache.set(key, c);
    return c;
  }
  function drawIcon(kind, x, y, s, a = 1) {
    const c = iconAt(kind, Math.round(s));
    if (!c) { ctx.beginPath(); ctx.arc(x, y, s / 3, 0, 7); ctx.fillStyle = COL[kind] || '#ff8a8a'; ctx.fill(); return; }
    if (a < 1) ctx.globalAlpha = a;
    ctx.drawImage(c, x - c.css / 2, y - c.css / 2, c.css, c.css);
    ctx.globalAlpha = 1;
  }
  /* one control point: its icon (s: icon size), a ring when selected, a blue badge when placed by hand */
  function marker(p, x, y, s, sel) {
    if (sel) {
      ctx.beginPath(); ctx.arc(x, y, s / 2 + 6, 0, 7);
      ctx.fillStyle = 'rgba(62,106,225,.28)'; ctx.fill();
      ctx.lineWidth = 2; ctx.strokeStyle = CSSV['--accent'] || '#3e6ae1'; ctx.stroke();
    }
    drawIcon(p.kind, x, y, s);
    if (p.pinned && !p.unused && !p.xpin) {
      const bx = x + s * 0.4, by = y - s * 0.4;
      ctx.beginPath(); ctx.arc(bx, by, 3.4, 0, 7);
      ctx.fillStyle = COL.pin; ctx.fill(); ctx.lineWidth = 1.5; ctx.strokeStyle = '#fff'; ctx.stroke();
    }
  }
  const PILL_COL = { gcp: '#ff7b7b', qc: '#5fd0f2', base: '#f5c451', x: '#ff9c9c' };

  function draw() {
    rafId = 0;
    const L = S.ui.layers;
    ctx.setTransform(V.dpr, 0, 0, V.dpr, 0, 0);
    ctx.fillStyle = CSSV['--map-ground'] || '#141516';
    ctx.fillRect(0, 0, V.w, V.h);
    const bm = BASEMAPS[S.ui.basemap] || BASEMAPS.none;
    for (const ly of bm.layers) {
      ctx.globalCompositeOperation = ly.blend || 'source-over'; ctx.globalAlpha = ly.alpha || 1;
      drawTiles(ly);
    }
    ctx.globalCompositeOperation = 'source-over'; ctx.globalAlpha = 1;
    if (bm.layers.length && bm.dim) { ctx.fillStyle = `rgba(0,0,0,${bm.dim})`; ctx.fillRect(0, 0, V.w, V.h); }
    const light = lightMap = !bm.layers.length && document.documentElement.dataset.theme === 'light';
    const ink = light ? '#171a20' : '#ffffff';

    // excluded input, faint
    for (const g of GF) {
      if (g.f.include || !inView(g.box, 20)) continue;
      ctx.beginPath(); for (const rings of g.polys) path(rings); for (const l of g.lines) linePath(l);
      ctx.setLineDash([4, 4]); ctx.lineWidth = 1.2; ctx.strokeStyle = light ? 'rgba(23,26,32,.45)' : 'rgba(255,255,255,.45)'; ctx.stroke(); ctx.setLineDash([]);
    }
    // segments: a light wash, so the points and the imagery stay readable
    if (G && L.segs) for (const g of G.segs) {
      if (!inView(g.bb, 10)) continue;
      const sel = g.s.id === S.sel, hov = S.hover && S.hover.seg === g.s.id;
      ctx.beginPath(); path(g.fly);
      ctx.fillStyle = alpha(g.s.color, sel ? 0.24 : hov ? 0.2 : 0.11); ctx.fill('evenodd');
      ctx.lineWidth = sel ? 1.8 : 1.3; ctx.strokeStyle = alpha(g.s.color, 0.9); ctx.stroke();
    }
    if (G && L.cores) for (const g of G.segs) {
      if (!inView(g.cb, 10)) continue;
      ctx.beginPath(); path(g.core);
      ctx.setLineDash([5, 4]); ctx.lineWidth = 1; ctx.strokeStyle = light ? 'rgba(23,26,32,.7)' : 'rgba(255,255,255,.75)'; ctx.stroke(); ctx.setLineDash([]);
    }
    // input areas and routes
    if (L.aoi) for (const g of GF) {
      if (!g.f.include || !inView(g.box, 20)) continue;
      ctx.beginPath(); for (const rings of g.polys) path(rings); for (const l of g.lines) linePath(l);
      const sel = S.selFeature === g.f.id;
      if (!light) { ctx.lineWidth = 4; ctx.strokeStyle = 'rgba(0,0,0,.35)'; ctx.stroke(); }
      ctx.lineWidth = sel ? 3 : 1.8; ctx.strokeStyle = sel ? CSSV['--accent'] || '#3e6ae1' : ink; ctx.stroke();
      for (const p of g.pts) { const [x, y] = toPx(p); ctx.beginPath(); ctx.arc(x, y, 3, 0, 7); ctx.fillStyle = COL.ref; ctx.fill(); }
    }
    // regularised outlines: the outline that was planned, where it differs from the input
    if (G && L.aoi) for (const g of G.regular) {
      if (!inView(g.bb, 20)) continue;
      ctx.beginPath(); path(g.poly);
      ctx.lineWidth = 4; ctx.strokeStyle = 'rgba(0,0,0,.4)'; ctx.stroke();
      ctx.setLineDash([7, 5]); ctx.lineWidth = 2; ctx.strokeStyle = COL.reg; ctx.stroke(); ctx.setLineDash([]);
    }
    if (G && L.zones) for (const z of G.zones) {
      if (!z.chords.length) continue;
      ctx.beginPath(); for (const c of z.chords) linePath(c);
      ctx.lineWidth = 5; ctx.strokeStyle = 'rgba(0,0,0,.45)'; ctx.stroke();
      ctx.setLineDash([10, 6]); ctx.lineWidth = 2.6; ctx.strokeStyle = COL.zone; ctx.stroke(); ctx.setLineDash([]);
    }
    // selected segment: outline and flight lines
    const selG = G && S.sel != null ? G.segs[S.sel] : null;
    if (selG) {
      ctx.beginPath(); path(selG.fly);
      ctx.lineWidth = 4.5; ctx.strokeStyle = 'rgba(0,0,0,.35)'; ctx.stroke();
      ctx.lineWidth = 2.4; ctx.strokeStyle = ink; ctx.stroke();
      if (L.lines) {
        if (!S.lines) S.lines = (selG.s.line ? E.corridorLines(selG.s.line, Math.max(1, +S.params.corridorWidth), S.params) : E.flightLines(selG.s.fly, S.params))
          .map(l => l.map(p => merc(p[0], p[1])));
        ctx.beginPath();
        S.lines.forEach((l, i) => { linePath(l); if (i + 1 < S.lines.length) { const n = S.lines[i + 1]; linePath([l[l.length - 1], n[0]]); } });
        ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(255,255,255,.7)'; ctx.stroke();
        if (S.lines.length) { const [x, y] = toPx(S.lines[0][0]); ctx.beginPath(); ctx.arc(x, y, 4.5, 0, 7); ctx.fillStyle = '#4fb39a'; ctx.fill(); ctx.lineWidth = 1.5; ctx.strokeStyle = '#fff'; ctx.stroke(); }
      }
    }
    // overlap heatmap, camera footprints & projection centres (precomputed Mercator + viewport culled)
    if (L.overlap || L.footprints || L.centers) {
      const ov = ensureFootprints();
      if (ov) {
        if (L.overlap) {
          const grid = ensureOverlapGrid();
          if (grid && ov.heatmapCanvas) {
            const [x0, y0] = toPx(merc(grid.lon0, grid.lat1)), [x1, y1] = toPx(merc(grid.lon1, grid.lat0));
            const prevSmooth = ctx.imageSmoothingEnabled;
            ctx.imageSmoothingEnabled = false;
            ctx.drawImage(ov.heatmapCanvas, x0, y0, x1 - x0, y1 - y0);
            ctx.imageSmoothingEnabled = prevSmooth;
          }
        }
        const [vx0, vy0] = fromPx(-20, -20), [vx1, vy1] = fromPx(V.w + 20, V.h + 20);
        if (L.footprints && ov.footprints.length) {
          const vis = [];
          for (const fp of ov.footprints) {
            const b = fp.bb;
            if (b[2] >= vx0 && b[0] <= vx1 && b[3] >= vy0 && b[1] <= vy1) vis.push(fp);
          }
          if (vis.length) {
            const stride = vis.length > 2000 ? Math.ceil(vis.length / 2000) : 1;
            ctx.beginPath();
            for (let i = 0; i < vis.length; i += stride) {
              const r = vis[i].mRing;
              const p0 = toPx(r[0]); ctx.moveTo(p0[0], p0[1]);
              for (let j = 1; j < r.length; j++) { const pj = toPx(r[j]); ctx.lineTo(pj[0], pj[1]); }
              ctx.closePath();
            }
            if (vis.length <= 250) { ctx.fillStyle = 'rgba(59,130,246,0.08)'; ctx.fill(); }
            ctx.lineWidth = 1; ctx.strokeStyle = 'rgba(59,130,246,0.65)'; ctx.stroke();
          }
        }
        if (L.centers && ov.footprints.length) {
          const visC = [];
          for (const fp of ov.footprints) {
            const c = fp.mCenter;
            if (c[0] >= vx0 && c[0] <= vx1 && c[1] >= vy0 && c[1] <= vy1) visC.push(c);
          }
          if (visC.length) {
            const stride = visC.length > 6000 ? Math.ceil(visC.length / 6000) : 1;
            if (visC.length > 1200) {
              ctx.fillStyle = '#8b5cf6';
              for (let i = 0; i < visC.length; i += stride) {
                const [px, py] = toPx(visC[i]);
                ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
              }
            } else {
              ctx.beginPath();
              for (let i = 0; i < visC.length; i += stride) {
                const [px, py] = toPx(visC[i]);
                ctx.moveTo(px + 2.6, py);
                ctx.arc(px, py, 2.6, 0, 7);
              }
              ctx.fillStyle = '#8b5cf6'; ctx.fill();
              ctx.lineWidth = 1; ctx.strokeStyle = '#ffffff'; ctx.stroke();
            }
          }
        }
      }
    }
    // base ranges
    if (G && L.bases) for (const b of G.bases) {
      const show = L.ranges || (selG && selG.s.station === b.p.name) || (S.hover && S.hover.pt === b.p) || S.selPoint === b.p;
      if (!show) continue;
      const [x, y] = toPx(b.m), r = b.r * scale();
      ctx.beginPath(); ctx.arc(x, y, r, 0, 7);
      ctx.fillStyle = 'rgba(245,184,46,.05)'; ctx.fill();
      ctx.setLineDash([6, 4]); ctx.lineWidth = 1.3; ctx.strokeStyle = 'rgba(245,184,46,.85)'; ctx.stroke(); ctx.setLineDash([]);
    }
    // points: markers first, then labels where they do not collide (hovered / selected ones always)
    const drag = DR && DR.point && DR.moved ? DR : null;
    const boxes = [], jobs = [];
    const mark = (x, y, r) => boxes.push([x - r, y - r, x + r, y + r]);
    const off = (x, y) => x < -20 || y < -20 || x > V.w + 20 || y > V.h + 20;
    const isHv = p => S.hover && S.hover.pt && (S.hover.pt === p || (p.pin && S.hover.pt.pin === p.pin));
    const isSl = p => S.selPoint && (S.selPoint === p || (p.pin && S.selPoint.pin === p.pin));
    if (G) {
      const res = mpp();
      const showLbl = L.labels && res < 4;                  // names only close in; hover or select a point for its name
      const tiny = res > 32, sz = res > 12 ? 0.78 : 1;     // zoomed out: small dots, so the areas stay readable
      if (tiny) {
        for (const g of G.pts) {
          if (!L[g.p.kind]) continue;
          const [x, y] = toPx(g.m);
          if (x < -5 || y < -5 || x > V.w + 5 || y > V.h + 5) continue;
          ctx.beginPath(); ctx.arc(x, y, 2.3, 0, 7); ctx.fillStyle = COL[g.p.kind]; ctx.fill();
        }
        if (L.bases) for (const b of G.bases) { const [x, y] = toPx(b.m); ctx.fillStyle = COL.base; ctx.fillRect(x - 2.5, y - 2.5, 5, 5); }
      }
      // automatic points removed by hand
      if (!tiny) for (const g of G.xs) {
        if (!L[g.p.was]) continue;
        const [x, y] = toPx(g.m);
        if (off(x, y)) continue;
        const hv = isHv(g.p), sl = isSl(g.p), s = hv || sl ? 18 : 14;
        marker(g.p, x, y, s, sl);
        mark(x, y, s / 2);
        if (hv || sl) jobs.push({ t: g.p.name, x, y, r: s / 2, kind: 'x', force: true, strong: sl });
      }
      if (!tiny && L.bases) for (const b of G.bases) {
        const [x, y] = toPx(b.m);
        if (off(x, y)) continue;
        const hv = isHv(b.p), sl = isSl(b.p);
        const s = (hv || sl ? 28 : 24) * sz;
        marker(b.p, x, y, s, sl);
        mark(x, y, s / 2);
        if (showLbl || hv || sl) jobs.push({ t: b.p.name, x, y, r: s / 2, kind: 'base', force: hv || sl, strong: sl });
      }
      for (const g of G.pts) {
        if (!L[g.p.kind]) continue;
        const hv = isHv(g.p), sl = isSl(g.p);
        if (tiny && !hv && !sl) continue;
        let [x, y] = toPx(g.m);
        if (drag && drag.point === g.p) [x, y] = [drag.x, drag.y];
        if (off(x, y)) continue;
        const s = (hv || sl ? 1.2 : 1) * (g.p.kind === 'gcp' ? 21 : 19) * sz;
        marker(g.p, x, y, s, sl);
        mark(x, y, s / 2 + 1);
        if (showLbl || hv || sl) jobs.push({ t: g.p.name, x, y, r: s / 2, kind: g.p.kind, force: hv || sl, strong: sl });
      }
      for (const g of G.unused) {
        if (!L[g.p.kind]) continue;
        let [x, y] = toPx(g.m);
        if (drag && drag.point && drag.point.pin === g.p.pin) [x, y] = [drag.x, drag.y];
        const hv = isHv(g.p), s = hv ? 22 : 19, r = s / 2 + 3;
        drawIcon(g.p.kind, x, y, s, 0.45);
        ctx.beginPath(); ctx.arc(x, y, r, 0, 7);
        ctx.setLineDash([3, 2]); ctx.lineWidth = 1.6; ctx.strokeStyle = COL[g.p.kind]; ctx.stroke(); ctx.setLineDash([]);
        mark(x, y, r);
        jobs.push({ t: 'not used', x, y, r, kind: g.p.kind, force: true });
      }
    }
    // point labels: right of the marker, else left; forced ones first so they win
    const free = b => !boxes.some(o => b[0] < o[2] && b[2] > o[0] && b[1] < o[3] && b[3] > o[1]);
    ctx.textBaseline = 'middle'; ctx.textAlign = 'left';
    jobs.sort((a, b) => b.force - a.force);
    for (const j of jobs) {
      const w = pillWidth(j.t);
      const spots = [j.x + j.r + 5, j.x - j.r - 5 - w];
      let at = spots.find(x0 => free([x0 - 1, j.y - 8, x0 + w + 1, j.y + 8]));
      if (at == null && j.force) at = spots[0];
      if (at == null) continue;
      boxes.push([at - 1, j.y - 8, at + w + 1, j.y + 8]);
      pill(j.t, at, j.y, PILL_COL[j.kind] || '#fff', j.strong);
    }
    // segment names where there is room
    if (G && L.labels && L.segs) {
      for (const g of G.segs) {
        if (!inView(g.cb)) continue;
        const a = toPx([g.cb[0], g.cb[1]]), b = toPx([g.cb[2], g.cb[3]]), w = Math.min(b[0] - a[0], b[1] - a[1]);
        if (w < 34) continue;
        const [x, y] = toPx(g.ctr);
        const big = w > 120, size = big ? 12.5 : 11;
        const multi = S.plan && S.plan.segments.filter(x => x.base === g.s.base).length > 1;
        const shortName = multi && g.s.name.includes('-') ? g.s.name.slice(g.s.name.lastIndexOf('-') + 1) : g.s.name;
        const txt = (big ? g.s.name : shortName) + (isReviewedId(g.s.id) ? ' ✓' : '');
        ctx.font = `600 ${size}px Outfit, system-ui, sans-serif`;
        const tw = ctx.measureText(txt).width;
        for (const dy of [0, -16, 16, -30, 30]) {
          const bx = [x - tw / 2 - 2, y + dy - 8, x + tw / 2 + 2, y + dy + 8];
          if (!free(bx)) continue;
          boxes.push(bx);
          label(txt, x - tw / 2, y + dy, size);
          break;
        }
      }
    }
    // measurement polyline (when measure tool is active or has vertices)
    if (S.measure.length) {
      const pts = S.measure.slice();
      if (S.mode === 'measure' && S.measureCur) pts.push(S.measureCur);
      const ms = pts.map(p => merc(p[0], p[1]));
      if (ms.length >= 2) {
        if (S.measure.length >= 3) {
          ctx.beginPath(); path([S.measure.map(p => merc(p[0], p[1]))]);
          ctx.fillStyle = 'rgba(62,106,225,.12)'; ctx.fill();
        }
        ctx.beginPath(); linePath(ms);
        ctx.lineWidth = 4; ctx.strokeStyle = 'rgba(0,0,0,.45)'; ctx.stroke();
        ctx.setLineDash([7, 5]); ctx.lineWidth = 2; ctx.strokeStyle = '#6da0ff'; ctx.stroke(); ctx.setLineDash([]);
        const fr = E.localFrame(pts[0][0], pts[0][1]);
        const xy = pts.map(p => fr.fwd(p[0], p[1]));
        ctx.textBaseline = 'middle'; ctx.textAlign = 'center';
        for (let i = 1; i < xy.length; i++) {
          const d = Math.hypot(xy[i][0] - xy[i - 1][0], xy[i][1] - xy[i - 1][1]);
          if (d < 0.5) continue;
          const a = toPx(ms[i - 1]), b = toPx(ms[i]);
          if (Math.hypot(b[0] - a[0], b[1] - a[1]) < 36) continue;
          label(d >= 1000 ? `${fmt(d / 1000, 2)} km` : `${fmt(d, d < 10 ? 1 : 0)} m`, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2 - 9, 11, 600, '#dbe8ff');
        }
        ctx.textAlign = 'left';
      }
      for (let i = 0; i < S.measure.length; i++) {
        const [px, py] = toPx(ms[i]);
        ctx.beginPath(); ctx.arc(px, py, 4.5, 0, 7);
        ctx.fillStyle = '#3e6ae1'; ctx.fill(); ctx.lineWidth = 1.6; ctx.strokeStyle = '#fff'; ctx.stroke();
      }
    }
    updateScale();
  }
  const isReviewedId = id => !!(S.plan && S.plan.segments[id] && isReviewed(S.plan.segments[id]));


  function updateScale() {
    const m = mpp() * 110;
    const pow = Math.pow(10, Math.floor(Math.log10(m)));
    const nice = [1, 2, 5, 10].map(x => x * pow).filter(x => x <= m).pop() || pow;
    $('scale').firstElementChild.style.width = (nice / mpp()).toFixed(0) + 'px';
    $('scale').lastElementChild.textContent = nice >= 1000 ? `${nice / 1000} km` : `${nice} m`;
    $('attrib').textContent = (BASEMAPS[S.ui.basemap] || BASEMAPS.none).attrib;
  }

  function resize() {
    const r = cv.getBoundingClientRect();
    V.w = Math.max(1, r.width); V.h = Math.max(1, r.height); V.dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(V.w * V.dpr); cv.height = Math.round(V.h * V.dpr);
    draw();
  }
  new ResizeObserver(resize).observe($('mapPane'));

  function fitTo(box, pad = 50, maxZ = 17) {
    if (!box || !isFinite(box[0])) return;
    const bw = Math.max(box[2] - box[0], 1e-9), bh = Math.max(box[3] - box[1], 1e-9);
    const z = Math.log2(Math.min((V.w - 2 * pad) / (bw * 256), (V.h - 2 * pad) / (bh * 256)));
    V.z = Math.max(2, Math.min(maxZ, z));
    V.cx = (box[0] + box[2]) / 2; V.cy = (box[1] + box[3]) / 2;
    requestDraw();
  }
  function fitView() {
    const inc = GF.filter(g => g.f.include);
    const use = inc.length ? inc : GF;
    if (!use.length) return;
    const box = [Infinity, Infinity, -Infinity, -Infinity];
    for (const g of use) { box[0] = Math.min(box[0], g.box[0]); box[1] = Math.min(box[1], g.box[1]); box[2] = Math.max(box[2], g.box[2]); box[3] = Math.max(box[3], g.box[3]); }
    fitTo(box);
  }
  function ensureVisible(bb) {
    const a = toPx([bb[0], bb[1]]), b = toPx([bb[2], bb[3]]);
    const big = b[0] - a[0] > V.w * 0.9 || b[1] - a[1] > V.h * 0.9, small = Math.max(b[0] - a[0], b[1] - a[1]) < 40;
    if (a[0] < 20 || a[1] < 60 || b[0] > V.w - 20 || b[1] > V.h - 40 || big || small) fitTo(bb, 90, 17);
  }
  function zoomAt(px, py, dz) {
    const before = fromPx(px, py);
    V.z = Math.max(1, Math.min(21, V.z + dz));
    const after = fromPx(px, py);
    V.cx += before[0] - after[0]; V.cy += before[1] - after[1];
    requestDraw();
  }

  // ---- hit testing ----
  function inRingM(p, r) {
    let c = false;
    for (let i = 0, j = r.length - 1; i < r.length; j = i++) {
      const a = r[i], b = r[j];
      if ((a[1] > p[1]) !== (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]) c = !c;
    }
    return c;
  }
  const inPolyM = (p, rings) => rings.reduce((c, r) => c !== inRingM(p, r), false);
  function hit(x, y) {
    if (!G) {
      const m = fromPx(x, y);
      for (const g of GF) if (g.f.usable && g.polys.some(rings => inPolyM(m, rings))) return { feat: g.f };
      return null;
    }
    let best = null, bd = 11;
    if (S.ui.layers.bases) for (const b of G.bases) { const [px, py] = toPx(b.m), d = Math.hypot(px - x, py - y); if (d < bd) { bd = d; best = { pt: b.p, base: true }; } }
    for (const g of G.pts.concat(G.unused)) {
      if (!S.ui.layers[g.p.kind]) continue;
      const [px, py] = toPx(g.m), d = Math.hypot(px - x, py - y);
      if (d < bd) { bd = d; best = { pt: g.p }; }
    }
    if (mpp() <= 32) for (const g of G.xs) {
      if (!S.ui.layers[g.p.was]) continue;
      const [px, py] = toPx(g.m), d = Math.hypot(px - x, py - y);
      if (d < Math.min(bd, 8)) { bd = d; best = { pt: g.p, x: true }; }
    }
    if (best) return best;
    const m = fromPx(x, y);
    for (const g of G.segs) if (m[0] >= g.cb[0] && m[0] <= g.cb[2] && m[1] >= g.cb[1] && m[1] <= g.cb[3] && inPolyM(m, g.core)) return { seg: g.s.id };
    for (const g of GF) if (g.f.include && g.polys.some(rings => inPolyM(m, rings))) return { feat: g.f };
    return null;
  }

  function placeTip(x, y) {
    const tip = $('tip');
    tip.hidden = false;
    const pr = $('mapPane').getBoundingClientRect();
    const tw = tip.offsetWidth, th = tip.offsetHeight;
    tip.style.left = Math.min(x + 16, pr.width - tw - 8) + 'px';
    tip.style.top = Math.min(y + 16, pr.height - th - 36) + 'px';
  }
  function showTip(hv, x, y) {
    const tip = $('tip');
    if (!hv) { tip.hidden = true; return; }
    let html = '';
    if (hv.seg != null) {
      const s = S.plan.segments[hv.seg];
      html = `<b>${esc(s.name)}</b>${isReviewed(s) ? ' <span class="ok-t">✓ reviewed</span>' : ''}<br><span class="k">Area</span> ${fmt(s.flyArea / 1e6, 3)} km² <span class="k">·</span> ${fmt(s.dims[0])} × ${fmt(s.dims[1])} m<br>` +
        `<span class="k">Flight</span> ≈ ${hm(s.est.minutes)}, ${s.est.lines} lines${s.station ? ` <span class="k">· base</span> ${esc(s.station)}` : ''}` +
        s.flags.filter(f => f[0] !== 'info').map(([lv, t]) => `<div class="f ${lv}">${esc(t)}</div>`).join('');
    } else if (hv.pt) {
      const p = hv.pt, crs = E.outputCrs(gridKey(S.ui.ptCrs), p.lon, p.lat), xy = crs.fwd(p.lon, p.lat);
      const segs = segNames(p);
      if (p.xpin) html = `<b>${esc(p.name)}</b><br>An automatic ${KIND[p.was]} was removed here by hand.<div class="f k">Right-click to restore it</div>`;
      else if (p.unused) html = `<b>${esc(p.name)}</b><br>It is outside every included area, so the plan leaves it out.<div class="f k">Drag it into an area, or right-click to remove it.</div>`;
      else html = `<b>${esc(p.name)}</b>${p.pinned ? ' <span class="k">· placed by hand</span>' : ''}<br>` +
        `<span class="k">Lat, Lon</span> <span class="mono">${p.lat.toFixed(7)}, ${p.lon.toFixed(7)}</span><br>` +
        `<span class="k">E, N</span> <span class="mono">${fmt(xy[0], 2)}, ${fmt(xy[1], 2)}</span><br>` +
        `<span class="k">${p.kind === 'base' || segs.length > 1 ? 'Serves' : 'Segment'}</span> ${esc(segs.slice(0, 4).join(', '))}${segs.length > 4 ? ` +${segs.length - 4}` : ''}` +
        (p.kind === 'base' ? `<br><span class="k">Range</span> ${fmt(p.range / 1000, 1)} km, furthest corner ${fmt(p.radius / 1000, 2)} km` : '') +
        (p.kind !== 'base' ? '<div class="f k">Drag to move · click for the card · right-click for more</div>' : '');
    } else if (hv.feat) {
      const f = hv.feat;
      html = `<b>${esc(f.name || 'Feature ' + f.index)}</b><br>${f.geom === 'line' ? fmt(f.size / 1000, 2) + ' km route' : km2(f.size) + ' km²'}${f.include ? '' : ' <span class="k">(not included)</span>'}`;
    }
    tip.innerHTML = html;
    placeTip(x, y);
  }
  /* while a point is dragged: which segments it would serve where it is */
  function dragTip(p, x, y) {
    if (!G) return;
    const m = fromPx(x, y);
    const gcp = p.kind === 'gcp', shared = gcp && S.params.shared;
    const segs = G.segs.filter(g => inPolyM(m, shared ? g.fly : g.core)).map(g => g.s.name);
    const n = segs.length;
    $('tip').innerHTML = `<b>${esc(p.name)}</b><br>` + (!n ? '<span class="f warn">Outside every segment: the plan would leave it out</span>'
      : `${n > 1 ? `<span class="ok-t">Serves ${n}</span>` : '<span class="k">In</span>'} ${esc(segs.slice(0, 4).join(', '))}${n > 4 ? ` +${n - 4}` : ''}`) +
      '<div class="f k">Esc to cancel</div>';
    placeTip(x, y);
  }

  function showCoords(x, y) {
    const [lon, lat] = unmerc(...fromPx(x, y));
    if (Math.abs(lat) > 85) { $('coords').textContent = ''; return; }
    const c = E.outputCrs(gridKey(S.ui.ptCrs), lon, lat), p = c.fwd(lon, lat);
    $('coords').textContent = `${lat.toFixed(6)}°, ${lon.toFixed(6)}°    ${c.short}  ${p[0].toFixed(1)} E  ${p[1].toFixed(1)} N`;
  }
  function updateMeasureHint() {
    if (S.mode !== 'measure') return;
    const pts = S.measure.slice();
    if (S.measureCur) pts.push(S.measureCur);
    if (pts.length < 2) {
      $('modeHint').textContent = S.measure.length ? 'Click the next point to measure. Backspace undoes · Esc stops.' : 'Click points on the map to measure distance. Esc to stop.';
      return;
    }
    const fr = E.localFrame(pts[0][0], pts[0][1]);
    const xy = pts.map(p => fr.fwd(p[0], p[1]));
    let total = 0;
    for (let i = 1; i < xy.length; i++) total += Math.hypot(xy[i][0] - xy[i - 1][0], xy[i][1] - xy[i - 1][1]);
    const leg = Math.hypot(xy[xy.length - 1][0] - xy[xy.length - 2][0], xy[xy.length - 1][1] - xy[xy.length - 2][1]);
    const fd = d => d >= 1000 ? `${fmt(d / 1000, 3)} km` : `${fmt(d, d < 10 ? 1 : 0)} m`;
    let msg = S.measure.length >= 2 ? `Total ${fd(total)} · last leg ${fd(leg)}` : `Distance ${fd(total)}`;
    if (S.measure.length >= 3) {
      const mxy = S.measure.map(p => fr.fwd(p[0], p[1]));
      const area = Math.abs(E.ringArea(mxy));
      msg += ` · area ${area >= 1e5 ? km2(area) + ' km²' : fmt(area / 1e4, 2) + ' ha'}`;
    }
    $('modeHint').textContent = `${msg} · Backspace undoes · Esc clears`;
  }

  // ---- mouse ----
  let DR = null;          // drag state
  const local = e => { const r = cv.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
  cv.addEventListener('pointerdown', e => {
    if (e.button !== 0) return;
    hideCtx();
    const [x, y] = local(e);
    const hv = S.mode ? null : hit(x, y);
    DR = { x0: x, y0: y, x, y, cx: V.cx, cy: V.cy, moved: false, point: hv && hv.pt && !hv.base && !hv.x ? hv.pt : null, hv };
    cv.setPointerCapture(e.pointerId);
  });
  cv.addEventListener('pointermove', e => {
    const [x, y] = local(e);
    showCoords(x, y);
    if (DR) {
      if (!DR.moved && Math.hypot(x - DR.x0, y - DR.y0) > 3) { DR.moved = true; $('tip').hidden = true; }
      if (!DR.moved) return;
      DR.x = x; DR.y = y;
      if (DR.point) { dragTip(DR.point, x, y); requestDraw(); return; }
      const k = scale();
      V.cx = DR.cx - (x - DR.x0) / k; V.cy = DR.cy - (y - DR.y0) / k;
      cv.classList.add('dragging');
      requestDraw();
      return;
    }
    if (S.mode) {
      cv.className = 'adding'; $('tip').hidden = true;
      if (S.mode === 'measure' && S.measure.length) { S.measureCur = unmerc(...fromPx(x, y)); updateMeasureHint(); requestDraw(); }
      return;
    }
    const hv = hit(x, y);
    const key = hv ? (hv.pt ? 'p' + ptKey(hv.pt) : hv.seg != null ? 's' + hv.seg : 'f' + hv.feat.id) : '';
    const old = S.hover ? (S.hover.pt ? 'p' + ptKey(S.hover.pt) : S.hover.seg != null ? 's' + S.hover.seg : S.hover.feat ? 'f' + S.hover.feat.id : '') : '';
    S.hover = hv;
    cv.className = hv && hv.pt && !hv.base && !hv.x ? 'onpoint' : hv ? 'onseg' : '';
    if (key !== old) requestDraw();
    showTip(hv, x, y);
  });
  cv.addEventListener('pointerup', e => {
    if (!DR) return;
    const d = DR;
    DR = null;
    cv.classList.remove('dragging');
    $('tip').hidden = true;
    const [x, y] = local(e);
    if (d.cancel) { requestDraw(); return; }
    if (d.moved && d.point) { movePoint(d.point, unmerc(...fromPx(x, y))); return; }
    if (d.moved) return;
    if (S.mode === 'measure') { S.measure.push(unmerc(...fromPx(x, y))); S.measureCur = null; updateMeasureHint(); requestDraw(); return; }
    if (S.mode) { addPin(S.mode, unmerc(...fromPx(x, y))); return; }
    const hv = d.hv;
    if (hv && hv.pt) selectPoint(hv.pt, false);
    else if (hv && hv.seg != null) { selectPoint(null); selectSegment(hv.seg, false); if (S.ui.tab !== 'segments') setTab('segments'); }
    else if (hv && hv.feat) { S.selFeature = hv.feat.id; markFeature(); const row = $('aoiList').querySelector(`[data-id="${CSS.escape(hv.feat.id)}"]`); if (row) row.scrollIntoView({ block: 'nearest' }); }
    else { selectPoint(null); selectSegment(null); S.selFeature = null; markFeature(); }
  });
  cv.addEventListener('pointerleave', () => { if (!DR) { S.hover = null; S.measureCur = null; $('tip').hidden = true; requestDraw(); } $('coords').textContent = ''; });
  cv.addEventListener('wheel', e => {
    e.preventDefault();
    const [x, y] = local(e);
    const d = e.deltaMode === 1 ? e.deltaY * 33 : e.deltaY;
    zoomAt(x, y, -d * 0.0024);
  }, { passive: false });
  cv.addEventListener('dblclick', e => {
    if (S.mode === 'measure') { setMode(null); return; }
    const [x, y] = local(e); zoomAt(x, y, e.shiftKey ? -1 : 1);
  });
  cv.addEventListener('contextmenu', e => {
    e.preventDefault();
    if (S.mode === 'measure') { setMode(null); return; }
    const [x, y] = local(e);
    const hv = hit(x, y);
    const ll = unmerc(...fromPx(x, y));
    const items = [];
    if (hv && hv.pt && hv.pt.xpin) {
      items.push(['h', hv.pt.name]);
      items.push(['Restore the automatic point', () => backToAuto(hv.pt)]);
    } else if (hv && hv.pt && !hv.base) {
      const p = hv.pt, other = p.kind === 'gcp' ? 'qc' : 'gcp';
      items.push(['h', p.name + (p.pinned && !p.unused ? ' · placed by hand' : '')]);
      if (p.pinned && !p.unused) items.push(['Back to automatic', () => backToAuto(p)]);
      else if (!p.pinned) items.push(['Pin it here', () => movePoint(p, [p.lon, p.lat])]);
      items.push([`Make it a ${KIND[other]} point`, () => convertPoint(p)]);
      items.push(['Remove this point', () => removePoint(p), 'danger']);
      items.push(['-']);
      items.push(['Copy its coordinates', () => copyCoords(p.lon, p.lat)]);
    } else {
      if (S.plan) {
        items.push(['Add a GCP here', () => addPin('gcp', ll)]);
        items.push(['Add a QC point here', () => addPin('qc', ll)]);
        if (hv && hv.seg != null) {
          const s = S.plan.segments[hv.seg];
          items.push(['-']);
          items.push([isReviewed(s) ? `Take the review mark off ${s.name}` : `Mark ${s.name} reviewed`, () => toggleReviewed(s, false)]);
        }
        items.push(['-']);
      }
      items.push(['Copy these coordinates', () => copyCoords(ll[0], ll[1])]);
    }
    const box = $('ctx');
    box.innerHTML = '';
    for (const [t, fn, cls] of items) box.append(t === 'h' ? h('div', { class: 'h' }, fn) : t === '-' ? h('div', { class: 'sep' }) : h('button', { class: cls || '', onclick: () => { hideCtx(); fn(); } }, t));
    box.hidden = false;
    const pr = $('mapPane').getBoundingClientRect();
    box.style.left = Math.min(x, pr.width - box.offsetWidth - 8) + 'px';
    box.style.top = Math.min(y, pr.height - box.offsetHeight - 8) + 'px';
    $('tip').hidden = true;
  });
  function hideCtx() { $('ctx').hidden = true; }
  document.addEventListener('pointerdown', e => { if (!$('ctx').contains(e.target)) hideCtx(); });
  async function copyCoords(lon, lat) {
    const c = E.outputCrs(gridKey(S.ui.ptCrs), lon, lat), xy = c.fwd(lon, lat);
    const t = `${lat.toFixed(9)}\t${lon.toFixed(9)}\t${xy[0].toFixed(3)}\t${xy[1].toFixed(3)}`;
    try { await navigator.clipboard.writeText(t); toast(`Copied: latitude, longitude, then ${c.label} easting, northing.`, 'ok', 3000); } catch (e) { toast('Could not copy to the clipboard.', 'err'); }
  }

  // ---- points moved, added or removed by hand (pins), with undo ----
  // A pin is {id, kind: 'gcp' | 'qc', lon, lat, from?: [lon, lat]} (from: where the automatic point was), or
  // {id, kind: 'x', was, lon, lat}: an automatic point removed. The engine keeps automatic points away from both.
  let pinSeq = 0;
  const newPinId = () => 'pin' + Date.now().toString(36) + (pinSeq++);
  function pushHistory(tag) {
    const now = Date.now();
    if (tag && S.histTag === tag && now - S.histT < 1500) { S.histT = now; return; }     // a run of nudges is one step
    S.histTag = tag || null; S.histT = now;
    S.undo.push(JSON.stringify(S.pins));
    if (S.undo.length > 200) S.undo.shift();
    S.redo = [];
  }
  function undoRedo(back) {
    const from = back ? S.undo : S.redo, to = back ? S.redo : S.undo;
    if (!from.length) return;
    to.push(JSON.stringify(S.pins));
    S.pins = JSON.parse(from.pop());
    S.histTag = null;
    pinsChanged();
  }
  function updateUndo() {
    $('undoBtn').disabled = !S.undo.length;
    $('redoBtn').disabled = !S.redo.length;
    const n = S.pins.length;
    $('clearPinsBtn').hidden = !n;
    $('clearPinsBtn').textContent = `${n} edit${n === 1 ? '' : 's'} · reset`;
  }
  function movePoint(p, [lon, lat], tag) {
    if (!Number.isFinite(lon) || !Number.isFinite(lat)) return;
    pushHistory(tag);
    let pin = p.pin && S.pins.find(x => x.id === p.pin);
    if (pin) { pin.lon = lon; pin.lat = lat; }
    else { pin = { id: newPinId(), kind: p.kind, origKind: p.kind, lon, lat, from: [p.lon, p.lat] }; S.pins.push(pin); }
    S.follow = pin.id;
    // shown at once; the re-plan follows
    p.lon = lon; p.lat = lat; p.pinned = true; p.pin = pin.id;
    const g = G && G.pts.concat(G.unused).find(x => x.p === p);
    if (g) g.m = merc(lon, lat);
    pinsChanged();
  }
  function nudge(dx, dy) {
    const p = S.selPoint;
    if (!p || p.xpin || (p.kind !== 'gcp' && p.kind !== 'qc')) return false;
    const fr = E.localFrame(p.lon, p.lat);
    movePoint(p, fr.inv(dx, dy), 'nudge');          // a run of nudges of the selected point is one undo step
    renderPtCard();
    return true;
  }
  function addPin(kind, [lon, lat]) {
    pushHistory();
    const id = newPinId();
    S.pins.push({ id, kind, lon, lat });
    S.follow = id;
    setMode(null);
    pinsChanged();
  }
  function convertPoint(p) {
    if (p.kind !== 'gcp' && p.kind !== 'qc') return;
    const other = p.kind === 'gcp' ? 'qc' : 'gcp';
    pushHistory();
    let pin = p.pin && S.pins.find(x => x.id === p.pin);
    if (pin) pin.kind = other;
    else { pin = { id: newPinId(), kind: other, origKind: p.kind, lon: p.lon, lat: p.lat, from: [p.lon, p.lat] }; S.pins.push(pin); }
    S.follow = pin.id;
    pinsChanged();
  }
  function removePoint(p) {
    if (p.kind !== 'gcp' && p.kind !== 'qc') return;
    pushHistory();
    const pin = p.pin && S.pins.find(x => x.id === p.pin);
    if (pin) {
      S.pins = S.pins.filter(x => x !== pin);
      // a moved automatic point stays away from where it was; one added by hand simply goes
      if (Array.isArray(pin.from)) S.pins.push({ id: newPinId(), kind: 'x', was: pin.origKind || pin.kind, lon: pin.from[0], lat: pin.from[1] });
    } else S.pins.push({ id: newPinId(), kind: 'x', was: p.kind, lon: p.lon, lat: p.lat });
    if (S.selPoint === p) S.selPoint = null;
    pinsChanged();
    toast(`${p.name} removed. Ctrl+Z brings it back.`, '', 3500);
  }
  function backToAuto(p) {
    if (!p.pin) return;
    pushHistory();
    S.pins = S.pins.filter(x => x.id !== p.pin);
    if (S.selPoint === p) S.selPoint = null;
    pinsChanged();
  }
  function pinsChanged() { updateUndo(); saveSettings(); schedule(0); requestDraw(); }
  $('clearPinsBtn').addEventListener('click', () => {
    const n = S.pins.length;
    if (!n) return;
    pushHistory();
    S.pins = [];
    pinsChanged();
    toast(`${n} edit${n === 1 ? '' : 's'} reset; every point is automatic again. Ctrl+Z brings them back.`, 'ok');
  });
  $('undoBtn').addEventListener('click', () => undoRedo(true));
  $('redoBtn').addEventListener('click', () => undoRedo(false));
  function setMode(m) {
    S.mode = S.mode === m ? null : m;
    if (S.mode !== 'measure') { S.measure = []; S.measureCur = null; }
    $('measureBtn').setAttribute('aria-pressed', String(S.mode === 'measure'));
    $('addGcpBtn').setAttribute('aria-pressed', String(S.mode === 'gcp'));
    $('addQcBtn').setAttribute('aria-pressed', String(S.mode === 'qc'));
    $('modeHint').hidden = !S.mode;
    if (S.mode === 'measure') updateMeasureHint();
    else $('modeHint').textContent = S.mode ? `Click the map to add a ${KIND[S.mode]} point. Esc to stop.` : '';
    cv.className = S.mode ? 'adding' : '';
    requestDraw();
  }
  $('measureBtn').addEventListener('click', () => setMode('measure'));
  $('addGcpBtn').addEventListener('click', () => { if (S.plan) setMode('gcp'); });
  $('addQcBtn').addEventListener('click', () => { if (S.plan) setMode('qc'); });
  $('fitBtn').addEventListener('click', fitView);
  $('zinBtn').addEventListener('click', () => zoomAt(V.w / 2, V.h / 2, 1));
  $('zoutBtn').addEventListener('click', () => zoomAt(V.w / 2, V.h / 2, -1));
  function buildBasemaps() {
    const box = $('baseList');
    box.append(h('div', { class: 'cap' }, 'Basemap'));
    for (const [k, b] of Object.entries(BASEMAPS)) box.append(h('button', { type: 'button', 'data-v': k }, b.name));
    box.addEventListener('click', e => {
      const b = e.target.closest('button[data-v]');
      if (!b) return;
      S.ui.basemap = b.dataset.v; showBasemap(); saveSettings(); requestDraw();
      $('baseMenu').open = false;
    });
  }
  function showBasemap() { pressSeg('baseList', S.ui.basemap); $('baseName').textContent = BASEMAPS[S.ui.basemap].name; }
  // an open menu closes on a click elsewhere
  document.addEventListener('pointerdown', e => { for (const d of document.querySelectorAll('details.more[open]')) if (!d.contains(e.target)) d.open = false; });

  function populateCrsSelects(lon, lat) {
    const rec = E.recommendCrs(lon, lat);
    for (const selId of ['exCrs', 'ptCrs']) {
      const el = $(selId);
      const prev = selId === 'exCrs' ? S.export.crs : S.ui.ptCrs;
      el.innerHTML = '';
      const gTop = h('optgroup', { label: `Recommended — ${rec.region}` },
        ...rec.top.map(c => h('option', { value: c.key }, `★ ${c.label}`)));
      const gOth = h('optgroup', { label: 'Other grids' },
        ...rec.others.map(c => h('option', { value: c.key }, c.label)));
      el.append(gTop, gOth);
      const allKeys = rec.top.concat(rec.others).map(c => c.key);
      const chosen = allKeys.includes(prev) ? prev : rec.top[0].key;
      el.value = chosen;
      if (selId === 'exCrs') S.export.crs = chosen;
      else S.ui.ptCrs = chosen;
    }
  }

  function ensureFootprints() {
    if (S.ovCache && S.ovCache.footprints) return S.ovCache;
    const fp = E.flightParams({ ...E.DEFAULTS, ...S.params });
    let footprints = [];
    if (S.eoStations && S.eoStations.length) {
      const fr = E.localFrame(S.eoStations[0].lon, S.eoStations[0].lat);
      footprints = S.eoStations.map(st => E.stationFootprint(st, fp.cam, 0, fr));
    } else if (S.plan && S.plan.segments && S.plan.segments.length) {
      footprints = E.cameraFootprints(S.plan, S.params);
    }
    if (!footprints.length) return null;
    for (const item of footprints) {
      const mRing = item.ring.map(p => merc(p[0], p[1]));
      let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
      for (const [mx, my] of mRing) {
        if (mx < x0) x0 = mx; if (mx > x1) x1 = mx;
        if (my < y0) y0 = my; if (my > y1) y1 = my;
      }
      item.mRing = mRing;
      item.mCenter = merc(item.lon, item.lat);
      item.bb = [x0, y0, x1, y1];
    }
    S.ovCache = { footprints, grid: null, heatmapCanvas: null };
    if ($('ovReadout') && !$('ovReadout').textContent) {
      $('ovReadout').textContent = `${S.eoStations ? 'EO' : 'Simulated'}: ${footprints.length} camera stations`;
    }
    return S.ovCache;
  }

  function ensureOverlapGrid() {
    const ov = ensureFootprints();
    if (!ov) return null;
    if (ov.grid) return ov.grid;
    const grid = E.overlapGrid(ov.footprints, 0);
    ov.grid = grid;
    if (grid) {
      const off = document.createElement('canvas');
      off.width = grid.width; off.height = grid.height;
      const octx = off.getContext('2d');
      const img = octx.createImageData(grid.width, grid.height);
      for (let i = 0; i < grid.counts.length; i++) {
        const c = grid.counts[i];
        if (!c) continue;
        const p = i * 4;
        let col;
        if (c <= 2) col = [220, 38, 38, 130];
        else if (c <= 4) col = [245, 158, 11, 130];
        else if (c <= 8) col = [34, 197, 94, 130];
        else col = [13, 148, 136, 130];
        img.data[p] = col[0]; img.data[p + 1] = col[1]; img.data[p + 2] = col[2]; img.data[p + 3] = col[3];
      }
      octx.putImageData(img, 0, 0);
      ov.heatmapCanvas = off;
      if (grid.stats && $('ovReadout')) {
        const st = grid.stats;
        $('ovReadout').textContent = `${S.eoStations ? 'EO' : 'Simulated'}: ${st.stations} imgs · mean ${fmt(st.meanOverlap, 1)}× · ≥5: ${fmt(st.pctGe5, 0)}% · GSD ${fmt(st.gsdMean, 2)} cm`;
      }
    }
    return grid;
  }

  $('eoLoadBtn').addEventListener('click', () => $('eoFileInp').click());
  $('eoFileInp').addEventListener('change', async e => {
    const file = e.target.files && e.target.files[0];
    e.target.value = '';
    if (!file) return;
    try {
      const text = await file.text();
      const mid = llMid();
      const crsObj = E.outputCrs(gridKey(S.ui.ptCrs), mid[0], mid[1]);
      const parsed = E.parseEoCsv(text, crsObj, S.params.alt, 0);
      if (!parsed.stations.length) { toast(parsed.warnings[0] || 'No EO stations parsed.', 'err'); return; }
      S.eoStations = parsed.stations;
      S.ovCache = null;
      S.ui.layers.overlap = true;
      S.ui.layers.centers = true;
      S.ui.layers.footprints = parsed.stations.length <= 1500;
      $('eoClearBtn').hidden = false;
      $('layerList').querySelectorAll('input').forEach((cb, idx) => {
        const k = LAYERS[idx] && LAYERS[idx][0];
        if (k === 'overlap' || k === 'centers') cb.checked = true;
        else if (k === 'footprints') cb.checked = S.ui.layers.footprints;
      });
      ensureOverlapGrid();
      renderLegend();
      requestDraw();
      toast(`Loaded ${parsed.stations.length} EO camera stations.`, 'ok');
    } catch (err) { toast(err.message, 'err'); }
  });
  $('eoClearBtn').addEventListener('click', () => {
    S.eoStations = null; S.ovCache = null; $('eoClearBtn').hidden = true;
    $('ovReadout').textContent = '';
    requestDraw();
  });

  function buildLayers() {
    const box = $('layerList');
    box.append(h('div', { class: 'cap' }, 'Show'));
    for (const [k, t] of LAYERS) {
      const cb = h('input', { type: 'checkbox' });
      cb.checked = !!S.ui.layers[k];
      cb.addEventListener('change', () => { S.ui.layers[k] = cb.checked; saveSettings(); renderLegend(); requestDraw(); });
      box.append(h('label', { class: 'check' }, cb, t));
    }
  }
  function renderLegend() {
    const L = S.ui.layers, el = $('legend'), P = S.plan;
    if (!P) { el.innerHTML = ''; return; }
    el.classList.toggle('open', !!S.ui.legend);
    const head = `<button class="lg-h" type="button" aria-expanded="${!!S.ui.legend}"><svg class="chev" viewBox="0 0 24 24"><path d="m9 6 6 6-6 6"/></svg>Legend</button>`;
    if (!S.ui.legend) { el.innerHTML = head; return; }
    const row = (sym, t) => `<div>${sym}<span>${t}</span></div>`;
    const parts = [];
    if (L.aoi) parts.push(row('<i class="ln" style="border-color:var(--text)"></i>', 'Area of interest'));
    if (L.aoi && P.regular && P.regular.length) parts.push(row(`<i class="dash" style="border-color:${COL.reg}"></i>`, 'Regularised outline'));
    if (L.segs) parts.push(row(`<i class="sw" style="background:${alpha(PALETTE[0], .2)};border:1.5px solid ${PALETTE[0]}"></i>`, 'Flight polygon'));
    if (L.cores) parts.push(row('<i class="dash" style="border-color:var(--text)"></i>', 'Cut (without overlap)'));
    if (L.zones && G && G.zones.length) parts.push(row(`<i class="dash" style="border-color:${COL.zone}"></i>`, 'Zone boundary'));
    if (L.footprints) parts.push(row('<i class="sw" style="background:rgba(59,130,246,.12);border:1.5px solid #3b82f6"></i>', 'Camera footprint'));
    if (L.centers) parts.push(row('<i class="dot" style="background:#8b5cf6"></i>', 'Projection centre'));
    if (L.overlap) parts.push(row('<i class="sw" style="background:rgba(34,197,94,.45);border:1.5px solid #22c55e"></i>', 'Overlap heatmap'));
    if (L.gcp) parts.push(row(SYM.gcp, 'GCP'));
    if (L.qc) parts.push(row(SYM.qc, 'QC (check) point'));
    if (L.bases && P.bases.length) parts.push(row(SYM.base, 'D-RTK base station'));
    if (P.points.some(p => p.pinned)) parts.push(row(SYM.pin, 'Placed by hand'));
    if (G && G.xs.length) parts.push(row(SYM.x, 'Removed by hand'));
    el.innerHTML = head + `<div class="lg-b">${parts.join('')}</div>`;
  }
  $('legend').addEventListener('click', e => { if (!e.target.closest('.lg-h')) return; S.ui.legend = !S.ui.legend; renderLegend(); saveSettings(); });


  // ------------------------------------------------------------------------------------------------
  // drop, keys, theme, help
  // ------------------------------------------------------------------------------------------------
  let dragDepth = 0;
  window.addEventListener('dragenter', e => { if (e.dataTransfer && [...e.dataTransfer.types].includes('Files')) { dragDepth++; $('drop').hidden = false; } });
  window.addEventListener('dragleave', () => { if (--dragDepth <= 0) { dragDepth = 0; $('drop').hidden = true; } });
  window.addEventListener('dragover', e => e.preventDefault());
  window.addEventListener('drop', async e => {
    e.preventDefault();
    dragDepth = 0; $('drop').hidden = true;
    const files = [...(e.dataTransfer.files || [])];
    if (!files.length) return;
    const big = files.find(f => f.size > 200 * 1024 * 1024);
    if (big) { toast(`${big.name} is too large to drop; use Open instead.`, 'err'); return; }
    try {
      const data = await Promise.all(files.map(f => new Promise((ok, bad) => {
        const r = new FileReader();
        r.onload = () => ok({ name: f.name, data: String(r.result).split(',')[1] || '' });
        r.onerror = () => bad(new Error('cannot read ' + f.name));
        r.readAsDataURL(f);
      })));
      S.droppedFiles = data;
      loadSources(await api('/api/read', { files: data, projected: S.settings.projected || 'EPSG:3440' }));
    } catch (err) { toast(err.message, 'err'); }
  });

  document.addEventListener('keydown', e => {
    const typing = /^(INPUT|SELECT|TEXTAREA)$/.test(document.activeElement.tagName);
    const k = e.key.toLowerCase();
    if (e.ctrlKey && k === 'o') { e.preventDefault(); openFiles(); return; }
    if (e.ctrlKey && k === 's') { e.preventDefault(); if (S.plan) doExport(false); return; }
    if (e.key === 'F1') { e.preventDefault(); help(); return; }
    if (typing || !$('modal').hidden) return;
    if (e.ctrlKey && !e.altKey && (k === 'z' || k === 'y')) { e.preventDefault(); undoRedo(k === 'z' && !e.shiftKey); return; }
    if (e.ctrlKey || e.altKey || e.metaKey) return;
    const arrows = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
    if (arrows[e.key] && S.selPoint) {
      const [dx, dy] = arrows[e.key], m = e.shiftKey ? 10 : 1;
      if (nudge(dx * m, dy * m)) { e.preventDefault(); return; }
    }
    if (e.key === 'Escape') {
      if (DR && DR.point) { DR.cancel = true; return; }
      if (S.mode) setMode(null);
      else if (!$('ctx').hidden) hideCtx();
      else if (S.selPoint) selectPoint(null);
      else selectSegment(null);
    }
    else if (k === 'f') fitView();
    else if (k === 'm') setMode('measure');
    else if (k === 'g') { if (S.plan) setMode('gcp'); }
    else if (k === 'q') { if (S.plan) setMode('qc'); }
    else if (e.key === ']' || e.key === 'PageDown') { e.preventDefault(); step(1); }
    else if (e.key === '[' || e.key === 'PageUp') { e.preventDefault(); step(-1); }
    else if (k === 'r') { const s = S.plan && S.sel != null ? S.plan.segments[S.sel] : null; if (s) toggleReviewed(s); else step(1, true); }
    else if (e.key === '+' || e.key === '=') zoomAt(V.w / 2, V.h / 2, 1);
    else if (e.key === '-') zoomAt(V.w / 2, V.h / 2, -1);
    else if (e.key === 'Backspace' && S.mode === 'measure' && S.measure.length) { e.preventDefault(); S.measure.pop(); updateMeasureHint(); requestDraw(); }
    else if ((e.key === 'Delete' || e.key === 'Backspace') && S.selPoint) { e.preventDefault(); if (S.selPoint.xpin) backToAuto(S.selPoint); else removePoint(S.selPoint); }
  });

  function applyTheme() {
    document.documentElement.dataset.theme = S.ui.theme;
    $('themeBtn').querySelector('use').setAttribute('href', S.ui.theme === 'dark' ? '#i-sun' : '#i-moon');
    readCss();
    requestDraw();
  }
  $('themeBtn').addEventListener('click', () => { S.ui.theme = S.ui.theme === 'dark' ? 'light' : 'dark'; applyTheme(); saveSettings(); });
  $('openBtn').addEventListener('click', () => openFiles());
  $('emptyOpen').addEventListener('click', () => openFiles());
  $('emptySample').addEventListener('click', () => S.sample && openFiles([S.sample]));
  $('exportBtn').addEventListener('click', () => {
    if (S.ui.tab !== 'export' && !S.folderSet && !S.folder) { setTab('export'); return; }
    doExport(false);
  });
  $('helpBtn').addEventListener('click', () => help());
  function help() {
    dialog(`<h2>How the plan is made</h2>
      <h3>Segments</h3>
      <p>Each part of the area is cut by parallel lines into strips, and each strip into blocks, so that every block has the same area.
      The count comes from the segment size: <b>Min</b> rounds the count down (no block is smaller), <b>Max</b> rounds it up (no block is larger), <b>Target</b> keeps blocks near the size.
      The settings you seldom change sit under <b>Advanced</b> in each section; point at a setting's name for what it does.</p>
      <ul><li><b>Longest side of a segment</b>: the manual's 2 km limit for one flight block. A longer block is halved, and this rule wins over the size.</li>
      <li><b>Cut direction</b>: <b>Auto</b> tries every direction (every 6°, plus the sides of the smallest rectangle round the part, then refined) and keeps the one with the most compact and even blocks.
      <b>Fixed</b> is an azimuth from north; a single area can have its own (point at the area in the list and type it).</li>
      <li><b>Zones for bent areas</b>: a part with arms in different directions (an L, a Z, a corridor that turns) is split at its inner corners when that gives better blocks, and every zone gets its own direction.</li>
      <li><b>Line up the cuts</b>: equal-area blocks in neighbouring strips end at slightly different places, so their corners sit a short way apart and each needs its own GCP.
      Where the size rule leaves room, the cuts are moved to meet in one line, so one point serves all four blocks.</li>
      <li><b>Regularise outlines</b> (experimental): a jagged or notched outline is straightened before it is cut. It only moves outwards, by at most the distance set, so nothing of the area of interest is lost; the extra strip is flown too. The planned outline is drawn dashed in orange, and the area list shows how much it grew.</li></ul>
      <h3>Overlap</h3>
      <p>The flight polygon of each segment reaches half of the overlap past every cut, so neighbouring flights overlap by the full amount, and never past the area's own edge.</p>
      <h3>GCPs: a frame round every block</h3>
      <p>Set <b>GCPs per segment</b> directly (optional per-km² density sits under <b>Advanced</b>). GCPs frame each block so the adjustment interpolates inside them and never extrapolates past them:</p>
      <ul><li>With <b>shared GCPs</b>, every edge two blocks have in common carries <b>Shared GCPs per common edge</b> points in the overlap on the cut (2: its two ends, where three or four blocks meet a single point serves them all; 3 adds the middle). Each shared point counts for every block whose flight polygon holds it.</li>
      <li><b>Anchor GCP in centre</b> (Advanced, on by default): when a block has 5 or more GCPs, one is anchored inside the middle to prevent vertical doming while the rest frame the perimeter.</li>
      <li><b>Min GCP spacing</b> (Advanced, Auto by default): scales automatically from segment size and GCP count so corners don't crowd without breaking framing; switch to Fixed to set a manual metre floor.</li>
      <li>The rest of each block's GCPs go to its open side and corners, pushed out towards its edge: a compact block gets a broad triangle or quad, a long one its two ends and its middle.</li></ul>
      <p>Without sharing, each block has its own independent GCPs kept clear of neighbouring overlaps.</p>
      <h3>QC points: inside the frame</h3>
      <p>Check points sit inside the shape the block's GCPs enclose, well clear of the GCPs, so they test the adjustment where it is weakest and never outside it.
      Within that, each goes as far as it can from every other check point, in its own block and the neighbouring ones; a block's only QC stays near its middle.
      Set <b>QC points per segment</b> directly; ratio and per-km² options sit under <b>Advanced</b>.</p>
      <h3>Reviewing and editing</h3>
      <p>Click a segment, or <b>Start the review</b>, to go through the segments one by one: its numbers, problems and points are listed, with <b>Mark reviewed, next</b> (<kbd>R</kbd>) to move on.
      The filter shows the segments to check, those not reviewed yet, or those edited by hand.</p>
      <p>Drag a point to move it; while dragging, the tip says which segments it would serve. Click a point for its card: type its latitude / longitude or easting / northing, or nudge it with the arrow keys.
      <b>Remove</b> takes an automatic point out: a small ✕ marks the spot, nothing is put in its place and the rest of the layout stays as it was (a segment left below its minimum gets a warning). <b>Restore</b> or <b>Automatic</b> undoes it.
      <b>+ GCP</b> / <b>+ QC</b> in the segment panel add a point at the emptiest spot of the segment.
      Every edit can be undone (<kbd>Ctrl</kbd>+<kbd>Z</kbd>) and is kept when the plan is redone.</p>
      <h3>Routes, base stations and flight time</h3>
      <p>Lines are planned as corridors of the given width, cut into pieces of at most the longest side, with GCPs alternating from side to side and at sharp bends.
      Segments are grouped so each group fits within the range of one D-RTK base, set at the centre of the smallest circle round its segments.
      The flight time is an estimate from the camera, altitude, overlaps and speed, with lines along each segment's long side, the turns and the take-off and landing.</p>
      <h3>Output</h3>
      <p>One KML per segment in the StandardKML layout that DJI Pilot 2 imports, and the control points as CSV and KML, each with latitude / longitude (WGS 84) and easting / northing (PSD93 / UTM 40N by default).</p>
      <h3>The map</h3>
      <p><img class="psym" src="/web/icons/gcp.png" alt=""> GCP · <img class="psym" src="/web/icons/qc.png" alt=""> QC point · <img class="psym" src="/web/icons/base.png" alt=""> D-RTK base · <img class="psym" src="/web/icons/removed.png" alt=""> removed by hand · a blue dot: placed by hand.
      Point names show when zoomed in close; point at a symbol for its name and coordinates. The legend opens from its corner.</p>
      <p>Basemaps: <b>Imagery</b> and <b>Imagery + relief</b> (Esri imagery with Esri's World Hillshade over it, for the lie of the land), <b>Topographic</b> (Esri), <b>OpenTopoMap</b> (contour map from OpenStreetMap and SRTM), <b>Streets</b> (OpenStreetMap) or none.
      They are free to view here; the tiles need an internet connection, and each map's credit is shown at the bottom right.</p>
      <p style="color:var(--faint);font-size:12px">Keys: <kbd>Ctrl</kbd>+<kbd>O</kbd> open · <kbd>Ctrl</kbd>+<kbd>S</kbd> export · <kbd>F</kbd> fit · <kbd>M</kbd> measure · <kbd>G</kbd> / <kbd>Q</kbd> add GCP / QC ·
        <kbd>]</kbd> <kbd>[</kbd> next / previous segment · <kbd>R</kbd> mark reviewed · <kbd>←</kbd><kbd>↑</kbd><kbd>→</kbd><kbd>↓</kbd> nudge a point · <kbd>Del</kbd> remove it ·
        <kbd>Ctrl</kbd>+<kbd>Z</kbd> / <kbd>Ctrl</kbd>+<kbd>Y</kbd> undo / redo · <kbd>Esc</kbd> cancel</p>`,
    [['Close', true, 'primary']]);
  }


  window.addEventListener('error', e => toast('Page error: ' + e.message, 'err'));
  window.addEventListener('pagehide', () => {
    const w = { w: window.outerWidth, h: window.outerHeight, x: window.screenX, y: window.screenY };
    const url = `/api/bye?t=${encodeURIComponent(window.TOKEN)}&page=${PAGE_ID}&w=${w.w}&h=${w.h}&x=${w.x}&y=${w.y}`;
    let payload;
    if (saveTimer) {
      clearTimeout(saveTimer); saveTimer = 0;
      payload = new Blob([JSON.stringify(buildSettingsPatch())], { type: 'application/json' });
    }
    try { navigator.sendBeacon(url, payload); } catch (e) { /* closing */ }
  });
  setInterval(() => api('/api/ping', { page: PAGE_ID }).then(r => { if (r && r.opened) loadSources(r.opened); }).catch(() => {}), 20000);

  // ------------------------------------------------------------------------------------------------
  // start
  // ------------------------------------------------------------------------------------------------
  async function init() {
    buildParams();
    buildExport();
    let res = {};
    try { res = await api('/api/init', { page: PAGE_ID }); } catch (e) { toast(e.message, 'err'); }
    const st = res.settings || {};
    S.settings = st;
    S.sample = res.sample || '';
    $('emptySample').hidden = !S.sample;
    $('buildInfo').textContent = res.version ? 'v' + res.version : '';
    const oldSchema = !st.schema || st.schema < SETTINGS_SCHEMA;
    if (st.params) for (const k of Object.keys(E.DEFAULTS)) if (st.params[k] != null && typeof st.params[k] === typeof E.DEFAULTS[k]) S.params[k] = st.params[k];
    if (oldSchema) {
      S.params.density = E.DEFAULTS.density;
      S.params.qcDensity = E.DEFAULTS.qcDensity;
      S.params.gcpApartMode = E.DEFAULTS.gcpApartMode;
    }
    if (st.ui) { S.ui = { ...S.ui, ...st.ui, layers: { ...DEF_UI.layers, ...(st.ui.layers || {}) }, fold: { ...(st.ui.fold || {}) }, adv: { ...(st.ui.adv || {}) } }; }
    if (!BASEMAPS[S.ui.basemap]) S.ui.basemap = 'imagery';
    if (st.export) S.export = { ...S.export, ...st.export, outputs: { ...DEF_EXPORT.outputs, ...(st.export.outputs || {}) } };
    if (oldSchema) S.export.outputs.geojson = false;
    // older settings: lat/lon only is now always written next to a grid; the overview KMZ is gone
    S.ui.ptCrs = gridKey(S.ui.ptCrs);
    S.export.crs = gridKey(S.export.crs);
    for (const k of Object.keys(S.export.outputs)) if (!OUTPUTS.some(o => o[0] === k)) delete S.export.outputs[k];
    if (!['all', 'check', 'open', 'edited'].includes(S.ui.segFilter)) S.ui.segFilter = 'all';
    if (!['all', 'gcp', 'qc', 'base', 'edited'].includes(S.ui.ptFilter)) S.ui.ptFilter = 'all';
    if (!['segments', 'points', 'export'].includes(S.ui.tab)) S.ui.tab = 'segments';
    for (const r of Object.values(rows)) r.set();
    applyTheme();
    applyFold();
    document.querySelectorAll('details.more-p[data-adv]').forEach(d => { d.open = !!S.ui.adv[d.dataset.adv]; });
    buildLayers();
    buildBasemaps();
    showBasemap();
    pressSeg('ptFilter', S.ui.ptFilter);
    pressSeg('segFilter', S.ui.segFilter);
    $('ptCrs').value = S.ui.ptCrs;
    updateUndo();
    setTab(S.ui.tab);
    refreshParamState();
    renderSources();
    renderSegTable();
    renderPoints();
    renderExport();
    resize();
    if (res.opened) loadSources(res.opened);
    if (document.fonts) document.fonts.ready.then(requestDraw);
  }
  window.__fp = { S, V, toPx, merc, open: openFiles, loadSources, selectSegment, selectPoint, step, get G() { return G; }, get busy() { return busy; } };     // for the automated UI test & QGIS bridge
  init();
})();
