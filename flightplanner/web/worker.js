/* Runs the planning engine off the page's thread. The page sends one request at a time and keeps only the
   newest pending one, so a result always belongs to the last request sent. The segmentation of each part is
   cached here between runs: changing only the control-point or flight settings re-plans in a fraction. */
importScripts('/web/engine.js');
const E = self.FPEngine;
let cache = new Map();

self.onmessage = e => {
  const m = e.data;
  if (m.reset) { cache = new Map(); return; }
  let last = 0;
  try {
    const plan = E.plan(m.features, m.q, m.pins || [], cache, (done, total) => {
      const now = Date.now();
      if (now - last > 60) { last = now; self.postMessage({ id: m.id, progress: done / total }); }
    });
    self.postMessage({ id: m.id, plan });
  } catch (err) {
    self.postMessage({ id: m.id, error: String((err && err.stack) || err) });
  }
};
