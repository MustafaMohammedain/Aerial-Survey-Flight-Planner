# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Option 2 — Embedded Standalone Web UI dialog backed by QWebEngineView + QWebChannel."""

import json
import os

from qgis.core import QgsSettings, QgsVectorLayer
from qgis.PyQt.QtCore import QFile, QIODevice, QObject, QUrl, pyqtSignal, pyqtSlot
from qgis.PyQt.QtGui import QDesktopServices
from qgis.PyQt.QtWidgets import (
    QDialog,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
)

from ..core import __version__, writers
from .compat import has_webengine, log_message, plugin_icon
from .layer_io import build_web_sources_payload, load_plan_to_qgis

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_WEB_DIR = os.path.join(_PLUGIN_DIR, "web")
_SETTINGS_KEY = "aerial_survey_flight_planner/web_settings"


def _import_webengine():
    """Import QtWebEngineWidgets / QtWebChannel lazily so plugin load never fails if unset."""
    if not has_webengine():
        return None, None, None, "PyQt WebEngine (QtWebEngineWidgets / QtWebChannel) is not installed."
    try:
        from qgis.PyQt.QtWebChannel import QWebChannel
        from qgis.PyQt.QtWebEngineWidgets import QWebEngineView
        try:
            from qgis.PyQt.QtWebEngineCore import QWebEngineSettings
        except ImportError:  # Qt5
            from qgis.PyQt.QtWebEngineWidgets import QWebEngineSettings
        return QWebChannel, QWebEngineView, QWebEngineSettings, None
    except (ImportError, RuntimeError) as exc:
        return None, None, None, str(exc)


def web_ui_status():
    """Return (available, reason) without crashing plugin initialization."""
    if not os.path.isfile(os.path.join(_WEB_DIR, "index.html")):
        return False, "Bundled web/index.html assets were not found in the plugin folder."
    _, view_cls, _, err = _import_webengine()
    return (view_cls is not None), (err or "")


def _read_qwebchannel_js():
    """Read bundled Qt qwebchannel.js so QWebEngineView never relies on cross-scheme qrc:// loads."""
    qf = QFile(":/qtwebchannel/qwebchannel.js")
    mode = getattr(QIODevice, "OpenModeFlag", QIODevice).ReadOnly
    if not qf.open(mode):
        return ""
    try:
        return bytes(qf.readAll()).decode("utf-8")
    finally:
        qf.close()


def build_bridge_html():
    """Return index.html patched with inlined qwebchannel.js and the QGIS fetch/Worker bridge."""
    index_path = os.path.join(_WEB_DIR, "index.html")
    with open(index_path, encoding="utf-8") as fh:
        html = fh.read()
    html = html.replace("__TOKEN__", "qgis").replace("__BUILD__", __version__)
    qwc_js = _read_qwebchannel_js()
    if qwc_js:
        qwc_tag = f"<script>\n{qwc_js}\n</script>\n"
    else:
        qwc_tag = '<script src="qrc:///qtwebchannel/qwebchannel.js"></script>\n'
    inject = qwc_tag + _BRIDGE_JS + "\n"
    html = html.replace('<script src="./app.js">', inject + '<script src="./app.js">')
    html = html.replace('<script src="/web/app.js">', inject + '<script src="./app.js">')
    return html


def is_web_ui_available():
    """Return True when PyQt WebEngine can be imported and web/index.html is bundled."""
    ok, _ = web_ui_status()
    return ok


_BRIDGE_JS = r"""
<script>
(() => {
  window.__qgisBridgeReady = new Promise((resolve) => {
    function connect() {
      if (typeof QWebChannel === 'undefined' || typeof qt === 'undefined' || !qt.webChannelTransport) {
        resolve(null);
        return;
      }
      new QWebChannel(qt.webChannelTransport, (ch) => {
        window.__qgisBridge = ch.objects.qgisBridge;
        resolve(window.__qgisBridge);
      });
    }
    if (document.readyState === 'loading') {
      document.addEventListener('DOMContentLoaded', connect, { once: true });
    } else {
      connect();
    }
  });

  const origFetch = window.fetch ? window.fetch.bind(window) : null;
  window.fetch = async function (url, opts) {
    const s = String(url || '');
    if (s.startsWith('/api/')) {
      const bridge = await window.__qgisBridgeReady;
      if (!bridge) {
        return { ok: false, status: 503, json: async () => ({ error: 'QGIS bridge unavailable' }) };
      }
      const bodyStr = (opts && opts.body) ? String(opts.body) : '{}';
      const raw = await new Promise((resolve) => {
        bridge.callApi(s, bodyStr, (resStr) => resolve(resStr));
      });
      return {
        ok: true,
        status: 200,
        json: async () => JSON.parse(raw || '{}'),
        text: async () => raw || '{}',
      };
    }
    if (origFetch) return origFetch(url, opts);
    throw new Error('fetch unavailable for ' + s);
  };

  if (navigator && navigator.sendBeacon) {
    const origBeacon = navigator.sendBeacon.bind(navigator);
    navigator.sendBeacon = function (url, data) {
      if (String(url || '').startsWith('/api/')) return true;
      return origBeacon(url, data);
    };
  }

  // In-page async shim for worker.js under file:// where Chromium forbids local Worker scripts
  const OrigWorker = window.Worker;
  window.Worker = function (scriptUrl) {
    const urlStr = String(scriptUrl || '');
    if (!urlStr.includes('worker.js')) {
      return OrigWorker ? new OrigWorker(scriptUrl) : {};
    }
    let cache = new Map();
    const w = {
      onmessage: null,
      onerror: null,
      postMessage(m) {
        setTimeout(() => {
          try {
            if (m && m.reset) { cache = new Map(); return; }
            const E = window.FPEngine;
            if (!E) throw new Error('Planning engine not loaded');
            let last = 0;
            const plan = E.plan(m.features, m.q, m.pins || [], cache, (done, total) => {
              const now = Date.now();
              if (now - last > 60) {
                last = now;
                if (w.onmessage) w.onmessage({ data: { id: m.id, progress: done / total } });
              }
            });
            if (w.onmessage) w.onmessage({ data: { id: m.id, plan } });
          } catch (err) {
            if (w.onmessage) w.onmessage({ data: { id: m.id, error: String((err && err.stack) || err) } });
          }
        }, 0);
      },
      terminate() {},
    };
    return w;
  };
})();
</script>
"""


class QgisWebBridge(QObject):
    """QWebChannel service translating /api/* calls from standalone app.js to PyQGIS."""

    def __init__(self, parent_widget, initial_sources=None):
        super().__init__(parent_widget)
        self._parent = parent_widget
        self._initial_sources = initial_sources

    @pyqtSlot(str, str, result=str)
    def callApi(self, path, body_json):
        clean_path = path.split("?", 1)[0]
        try:
            body = json.loads(body_json) if body_json else {}
        except (ValueError, TypeError):
            body = {}

        if clean_path == "/api/init":
            raw = QgsSettings().value(_SETTINGS_KEY, "{}")
            try:
                settings = json.loads(raw) if isinstance(raw, str) and raw.strip() else {}
            except (ValueError, TypeError):
                settings = {}
            return json.dumps({
                "version": __version__,
                "settings": settings,
                "sample": "",
                "opened": self._initial_sources,
            })

        if clean_path == "/api/settings":
            try:
                old_raw = QgsSettings().value(_SETTINGS_KEY, "{}")
                cur = json.loads(old_raw) if isinstance(old_raw, str) and old_raw.strip() else {}
                if isinstance(body, dict):
                    cur.update(body)
                QgsSettings().setValue(_SETTINGS_KEY, json.dumps(cur))
            except (ValueError, TypeError) as exc:
                log_message(f"Could not persist Web UI settings: {exc}")
            return json.dumps({"ok": True})

        if clean_path == "/api/open":
            paths, _ = QFileDialog.getOpenFileNames(
                self._parent,
                "Open area of interest",
                "",
                "Vector & Survey files (*.kml *.kmz *.shp *.geojson *.json *.gpkg *.gpx);;All files (*.*)",
            )
            if not paths:
                return json.dumps({"cancelled": True})
            sources = []
            errors = []
            for fp in paths:
                vl = QgsVectorLayer(fp, os.path.splitext(os.path.basename(fp))[0], "ogr")
                if not vl.isValid():
                    errors.append(f"Could not read vector file: {os.path.basename(fp)}")
                    continue
                payload = build_web_sources_payload(vl)
                sources.extend(payload.get("sources") or [])
                errors.extend(payload.get("errors") or [])
            return json.dumps({"sources": sources, "errors": errors})

        if clean_path == "/api/folder":
            initial = (body.get("initial") or "").strip() if isinstance(body, dict) else ""
            folder = QFileDialog.getExistingDirectory(self._parent, "Choose export folder", initial)
            return json.dumps({"folder": folder or ""})

        if clean_path == "/api/export":
            plan_payload = body.get("plan") if isinstance(body, dict) else None
            overwrite = bool(body.get("overwrite")) if isinstance(body, dict) else False
            if not isinstance(plan_payload, dict):
                return json.dumps({"error": "Missing flight plan payload."})
            try:
                res = writers.export_plan(plan_payload, overwrite=overwrite)
                return json.dumps(res)
            except writers.ExportError as exc:
                return json.dumps({"error": str(exc)})

        if clean_path == "/api/reveal":
            target = (body.get("path") or "").strip() if isinstance(body, dict) else ""
            if target and os.path.exists(target):
                QDesktopServices.openUrl(QUrl.fromLocalFile(target))
            return json.dumps({"ok": True})

        return json.dumps({"ok": True})


class StandaloneWebDialog(QDialog):
    """Embedded standalone Flight Planner HTML/JS/CSS window integrated with QGIS layers."""

    planSyncedToQgis = pyqtSignal(dict, dict, str, str)

    def __init__(self, iface, layer_getter=None, crs_getter=None, parent=None):
        super().__init__(parent or (iface.mainWindow() if iface else None))
        self.iface = iface
        self._layer_getter = layer_getter
        self._crs_getter = crs_getter
        self.setWindowTitle(f"Aerial Survey Flight Planner — Standalone Web UI (v{__version__})")
        self.setWindowIcon(plugin_icon())
        self.resize(1340, 860)

        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        bar = QHBoxLayout()
        bar.setSpacing(8)
        self.pullBtn = QPushButton("Pull Active QGIS Layer -> Web UI")
        self.pushBtn = QPushButton("Load Plan -> QGIS Layers (Auto-Styled)")
        self.statusLabel = QLabel("Standalone web interface connected directly to QGIS.")
        bar.addWidget(self.pullBtn)
        bar.addWidget(self.pushBtn)
        bar.addWidget(self.statusLabel, 1)
        root.addLayout(bar)

        QWebChannel, QWebEngineView, QWebEngineSettings, err = _import_webengine()
        if QWebEngineView is None:
            raise RuntimeError(err or "QtWebEngineWidgets is unavailable.")

        initial_sources = self._extract_current_sources()
        self._bridge = QgisWebBridge(self, initial_sources=initial_sources)
        self._channel = QWebChannel(self)
        self._channel.registerObject("qgisBridge", self._bridge)

        self._view = QWebEngineView(self)
        settings = self._view.settings()
        web_attr = getattr(QWebEngineSettings, "WebAttribute", QWebEngineSettings)
        for attr_name in ("LocalContentCanAccessRemoteUrls", "LocalContentCanAccessFileUrls"):
            attr = getattr(web_attr, attr_name, None)
            if attr is not None:
                settings.setAttribute(attr, True)

        self._view.page().setWebChannel(self._channel)
        root.addWidget(self._view, 1)

        self.pullBtn.clicked.connect(self.pull_active_layer)
        self.pushBtn.clicked.connect(self.push_plan_to_qgis)

        self._load_html()

    def _active_layer(self):
        if callable(self._layer_getter):
            layer, sel_only, name_field = self._layer_getter()
            if isinstance(layer, QgsVectorLayer):
                return layer, sel_only, name_field
        layer = self.iface.activeLayer() if self.iface else None
        if isinstance(layer, QgsVectorLayer):
            return layer, False, ""
        return None, False, ""

    def _extract_current_sources(self):
        layer, sel_only, name_field = self._active_layer()
        if layer is None:
            return None
        payload = build_web_sources_payload(layer, selected_only=sel_only, name_field=name_field)
        if payload.get("sources"):
            return payload
        return None

    def _load_html(self):
        self._view.setHtml(build_bridge_html(), QUrl.fromLocalFile(_WEB_DIR + os.sep))

    def pull_active_layer(self):
        layer, sel_only, name_field = self._active_layer()
        if layer is None:
            QMessageBox.information(
                self, "No Vector Layer", "Select a polygon or line layer in QGIS first."
            )
            return
        payload = build_web_sources_payload(layer, selected_only=sel_only, name_field=name_field)
        js = f"if (window.__fp && window.__fp.loadSources) window.__fp.loadSources({json.dumps(payload)});"
        self._view.page().runJavaScript(js)
        self.statusLabel.setText(f"Pulled layer '{layer.name()}' into Standalone Web UI.")

    def push_plan_to_qgis(self):
        js = (
            "(() => {"
            " if (!window.__fp || !window.__fp.S || !window.__fp.S.plan) return null;"
            " const S = window.__fp.S;"
            " return JSON.stringify({ plan: S.plan, params: S.params, crs: (S.export && S.export.crs) || 'psd93-utm40', name: S.name || 'Aerial Survey Plan' });"
            "})()"
        )
        self._view.page().runJavaScript(js, self._on_web_plan_received)

    def _on_web_plan_received(self, raw):
        if not raw:
            QMessageBox.information(
                self, "No Plan Yet", "Open or pull an AOI and let the Web UI finish planning first."
            )
            return
        try:
            data = json.loads(raw)
        except (ValueError, TypeError) as exc:
            QMessageBox.warning(self, "Read Failed", f"Could not read plan from Web UI: {exc}")
            return
        result = data.get("plan") or {}
        params = data.get("params") or {}
        grid_key = data.get("crs") or "psd93-utm40"
        name = (data.get("name") or "Aerial Survey Plan").strip()
        if not result.get("segments"):
            QMessageBox.information(self, "Empty Plan", "The Web UI plan has no segments.")
            return
        target_crs = self._crs_getter() if callable(self._crs_getter) else None
        if target_crs is None:
            layer, _, _ = self._active_layer()
            if layer is not None and layer.crs().isValid():
                target_crs = layer.crs()
        load_plan_to_qgis(
            result, params, grid_key=grid_key, target_crs=target_crs, group_name=f"{name} (Plan)"
        )
        self.planSyncedToQgis.emit(result, params, grid_key, name)
        st = result.get("stats") or {}
        self.statusLabel.setText(
            f"Loaded {st.get('segments', 0)} segments, {st.get('gcp', 0)} GCP & {st.get('qc', 0)} QC into QGIS."
        )
