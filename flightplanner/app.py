"""The Flight Planner window: a small server on 127.0.0.1 serves the page in web/, shown in a
Microsoft Edge app window. Planning runs in the page (web/engine.js, in a worker); this side
reads the input files, shows the Windows file dialogs and writes the results.

The server stops by itself a few seconds after the last window closes. Settings are kept in
%APPDATA%\\Flight Planner\\settings.json.
"""
import base64
import json
import mimetypes
import os
import queue
import secrets
import subprocess
import sys
import threading
import time
import traceback
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import __version__, readers, writers

APP = "Flight Planner"
BUILD = __version__ + "-2026-12-07"
HERE = Path(__file__).resolve().parent
WEB = HERE / "web"
SAMPLE = HERE.parent / "Guide & Sample" / "Topo_Requested_Area.kmz"
DATA_DIR = os.path.join(os.environ.get("APPDATA") or os.path.expanduser("~"), APP)
SETTINGS_FILE = os.path.join(DATA_DIR, "settings.json")
LOCK_FILE = os.path.join(DATA_DIR, "server.json")
DEFAULT_PORT = 8781
MAX_BODY_BYTES = 256 * 1024 * 1024
TOKEN = secrets.token_urlsafe(18)
CREATE_NO_WINDOW = 0x08000000
GRACE_S = 4
STALE_S = 15 * 60
FIRST_WINDOW_S = 120

SERVER = None
LOCK = threading.Lock()
DIALOG_LOCK = threading.Lock()
_DIALOG_Q = None
PAGES = {}
STATE = {"seen_page": False, "last_close": None, "files": []}
FILETYPES = [("Areas and routes", "*.kml *.kmz *.shp *.zip *.geojson *.json *.gpkg *.gpx *.csv *.txt"),
             ("KML / KMZ", "*.kml *.kmz"), ("Shapefile", "*.shp *.zip"), ("GeoJSON", "*.geojson *.json"),
             ("GeoPackage", "*.gpkg"), ("GPX", "*.gpx"), ("CSV points", "*.csv *.txt"), ("All files", "*.*")]


def log(msg):
    try:
        sys.stdout.write(msg + "\n")
        sys.stdout.flush()
    except Exception:
        pass


# ---- settings ----------------------------------------------------------------------------------------
def load_settings():
    try:
        with open(SETTINGS_FILE, "r", encoding="utf-8") as fh:
            data = json.load(fh)
            return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save_settings(patch):
    with LOCK:
        s = load_settings()
        s.update(patch)
        try:
            os.makedirs(DATA_DIR, exist_ok=True)
            tmp = "%s.%d.tmp" % (SETTINGS_FILE, os.getpid())
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(s, fh, ensure_ascii=False, indent=1)
            os.replace(tmp, SETTINGS_FILE)
        except OSError:
            pass


# ---- reading -----------------------------------------------------------------------------------------
def read_paths(paths, projected="EPSG:3440"):
    out, errors = [], []
    for p in paths:
        try:
            out += readers.to_json(readers.read_path(p, projected), os.path.abspath(p))
        except (readers.ReadError, readers.crsmod.CrsError) as exc:
            errors.append("%s: %s" % (os.path.basename(p), exc))
        except Exception as exc:
            errors.append("%s: %s" % (os.path.basename(p), exc or exc.__class__.__name__))
    return {"sources": out, "errors": errors}


def read_dropped(files, projected="EPSG:3440"):
    """files: [{name, data (base64)}] from a drop on the page. A shapefile's .dbf/.prj/.cpg
    travel with it and are matched by name."""
    blobs = {}
    out, errors = [], []
    for f in files:
        fname = str(f.get("name") or "file")
        try:
            blobs[fname] = base64.b64decode(f.get("data") or "", validate=False)
        except Exception as exc:
            errors.append("%s: invalid file data (%s)" % (fname, exc))
    side_ext = (".dbf", ".prj", ".cpg", ".shx", ".qmd", ".sbn", ".sbx", ".xml")
    for name, data in blobs.items():
        low = name.lower()
        if low.endswith(side_ext):
            continue
        side = {}
        if low.endswith(".shp"):
            stem = name[:-4].lower()
            for other, d in blobs.items():
                ol = other.lower()
                for ext in (".dbf", ".prj", ".cpg"):
                    if ol == stem + ext:
                        side[ext] = d
        try:
            out += readers.to_json(readers.read_bytes(data, name, side, projected), "")
        except (readers.ReadError, readers.crsmod.CrsError) as exc:
            errors.append("%s: %s" % (name, exc))
        except Exception as exc:
            errors.append("%s: %s" % (name, exc or exc.__class__.__name__))
    if not out and not errors:
        errors.append("Drop the .shp together with its .dbf and .prj files, or a KML, KMZ, zip, GeoJSON, GeoPackage, GPX or CSV file.")
    return {"sources": out, "errors": errors}


# ---- Windows dialogs (single dedicated tkinter thread, on top of the app window) ----------------------
def _dialog_loop(q):
    while True:
        fn, done = q.get()
        try:
            import tkinter as tk
            root = tk.Tk()
            root.withdraw()
            try:
                root.attributes("-topmost", True)
                root.update()
                res = fn(root)
            finally:
                root.destroy()
            done.put((True, res))
        except Exception as exc:
            done.put((False, exc))


def _tk_dialog(fn):
    global _DIALOG_Q
    with DIALOG_LOCK:
        if _DIALOG_Q is None:
            _DIALOG_Q = queue.Queue()
            threading.Thread(target=_dialog_loop, args=(_DIALOG_Q,), daemon=True).start()
        done = queue.Queue(maxsize=1)
        _DIALOG_Q.put((fn, done))
        ok, val = done.get()
        if not ok:
            raise val
        return val


def ask_open(initial):
    from tkinter import filedialog
    res = _tk_dialog(lambda root: filedialog.askopenfilenames(parent=root, title="Open an area of interest (SoW / AOI)",
                                                             initialdir=initial or None, filetypes=FILETYPES))
    return list(res or [])


def ask_folder(initial):
    from tkinter import filedialog
    res = _tk_dialog(lambda root: filedialog.askdirectory(parent=root, title="Folder for the flight plan", initialdir=initial or None, mustexist=False))
    return res or ""


def reveal(path):
    path = os.path.normpath(path)
    try:
        if os.path.isfile(path):
            subprocess.Popen(["explorer", "/select,", path])
        elif os.path.isdir(path):
            os.startfile(path)
    except OSError:
        pass


# ---- lifecycle ---------------------------------------------------------------------------------------
def page_seen(pid):
    with LOCK:
        PAGES[pid or "?"] = time.time()
        STATE["seen_page"] = True
        STATE["last_close"] = None


def page_closed(pid):
    with LOCK:
        PAGES.pop(pid or "?", None)
        if not PAGES:
            STATE["last_close"] = time.time()


def shutdown(reason):
    log("Stopping: " + reason)
    if SERVER is not None:
        threading.Thread(target=SERVER.shutdown, daemon=True).start()


def watchdog():
    start = time.time()
    while True:
        time.sleep(1)
        now = time.time()
        with LOCK:
            for pid, t in list(PAGES.items()):
                if now - t > STALE_S:
                    PAGES.pop(pid, None)
                    if not PAGES:
                        STATE["last_close"] = now
            seen, closed, alive = STATE["seen_page"], STATE["last_close"], bool(PAGES)
        if not seen and now - start > FIRST_WINDOW_S:
            return shutdown("no window opened")
        if seen and not alive and closed and now - closed > GRACE_S:
            return shutdown("window closed")


# ---- HTTP --------------------------------------------------------------------------------------------
STATIC = {"app.js", "app.css", "engine.js", "worker.js", "fonts/outfit.woff", "fonts/geistmono.woff2", "icon.svg",
          "icons/gcp.png", "icons/qc.png", "icons/base.png", "icons/removed.png"}


class Handler(BaseHTTPRequestHandler):
    server_version = "FlightPlanner/1"

    def log_message(self, *args):
        pass

    def _host_ok(self):
        return (self.headers.get("Host") or "").split(":")[0] in ("127.0.0.1", "localhost")

    def _send(self, code, body, ctype, cache="no-store"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", cache)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

    def do_GET(self):
        url = urlparse(self.path)
        if not self._host_ok():
            return self._json({"error": "forbidden"}, 403)
        if url.path in ("/", "/index.html"):
            page = (WEB / "index.html").read_text(encoding="utf-8").replace("__TOKEN__", TOKEN).replace("__BUILD__", BUILD)
            return self._send(200, page.encode("utf-8"), "text/html; charset=utf-8")
        if url.path in ("/favicon.ico", "/favicon.svg"):
            return self._send(200, (WEB / "icon.svg").read_bytes(), "image/svg+xml", "max-age=86400")
        rel = url.path.lstrip("/")
        if rel.startswith("web/") and rel[4:] in STATIC:
            p = WEB / rel[4:]
            ctype = {".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8", ".woff": "font/woff",
                     ".woff2": "font/woff2", ".svg": "image/svg+xml"}.get(p.suffix, mimetypes.guess_type(p.name)[0] or "application/octet-stream")
            cache = "max-age=31536000, immutable" if p.suffix in (".woff", ".woff2") else "no-store"
            return self._send(200, p.read_bytes(), ctype, cache)
        return self._json({"error": "not found"}, 404)

    def _read_body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            return None, "invalid Content-Length"
        if n < 0 or n > MAX_BODY_BYTES:
            return None, "request body too large"
        raw = self.rfile.read(n) if n else b""
        if not raw:
            return {}, None
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
            return (body if isinstance(body, dict) else {}), None
        except (ValueError, UnicodeDecodeError) as exc:
            return None, "invalid JSON (%s)" % exc

    def do_POST(self):
        url = urlparse(self.path)
        if url.path == "/api/bye":
            qs = parse_qs(url.query)
            if self._host_ok() and qs.get("t", [""])[0] == TOKEN:
                patch = {}
                try:
                    win = {k: int(float(qs.get(k, ["0"])[0])) for k in ("w", "h", "x", "y")}
                    if win["w"] > 300 and win["h"] > 200 and -10000 < win["x"] < 10000 and -10000 < win["y"] < 10000:
                        patch["window"] = win
                except ValueError:
                    pass
                body, err = self._read_body()
                if not err and body:
                    for k in ("schema", "params", "ui", "export", "files", "projected", "lastDir", "lastFolder"):
                        if k in body:
                            patch[k] = body[k]
                if patch:
                    save_settings(patch)
                page_closed(qs.get("page", [""])[0])
            return self._json({"ok": True})
        if not self._host_ok() or self.headers.get("X-Token") != TOKEN:
            return self._json({"error": "forbidden"}, 403)
        body, err = self._read_body()
        if err:
            return self._json({"error": err}, 400)
        try:
            path = url.path
            if path == "/api/init":
                page_seen(body.get("page"))
                with LOCK:
                    files, STATE["files"] = STATE["files"], []
                out = {"settings": load_settings(), "build": BUILD, "version": __version__,
                       "sample": str(SAMPLE) if SAMPLE.is_file() else ""}
                if files:
                    out["opened"] = read_paths(files, load_settings().get("projected", "EPSG:3440"))
                return self._json(out)
            if path == "/api/ping":
                if not body.get("page"):        # a second launch checking that this server is alive
                    return self._json({"ok": True})
                page_seen(body["page"])
                with LOCK:
                    files, STATE["files"] = STATE["files"], []
                projected = load_settings().get("projected", "EPSG:3440")
                return self._json({"ok": True, "opened": read_paths(files, projected) if files else None})
            if path == "/api/queue":
                with LOCK:
                    STATE["files"] += [p for p in body.get("files") or [] if os.path.isfile(p)]
                return self._json({"ok": True})
            if path == "/api/settings":
                save_settings({k: body[k] for k in ("schema", "params", "ui", "export", "files", "projected", "lastDir", "lastFolder") if k in body})
                return self._json({"ok": True})
            if path == "/api/open":
                paths = body.get("paths") or ask_open(body.get("initial") or load_settings().get("lastDir"))
                if not paths:
                    return self._json({"cancelled": True})
                save_settings({"lastDir": os.path.dirname(paths[0])})
                return self._json(read_paths(paths, body.get("projected") or "EPSG:3440"))
            if path == "/api/read":
                return self._json(read_dropped(body.get("files") or [], body.get("projected") or "EPSG:3440"))
            if path == "/api/folder":
                folder = ask_folder(body.get("initial") or "")
                return self._json({"folder": folder} if folder else {"cancelled": True})
            if path == "/api/export":
                res = writers.export(body.get("plan") or {}, bool(body.get("overwrite")))
                if res.get("written"):
                    save_settings({"lastFolder": res["folder"]})
                return self._json(res)
            if path == "/api/reveal":
                reveal(body.get("path") or "")
                return self._json({"ok": True})
            if path == "/api/quit":
                shutdown("asked to quit")
                return self._json({"ok": True})
        except writers.ExportError as exc:
            return self._json({"error": str(exc)}, 400)
        except Exception as exc:
            traceback.print_exc()
            return self._json({"error": str(exc) or exc.__class__.__name__}, 400)
        return self._json({"error": "not found"}, 404)


# ---- launch ------------------------------------------------------------------------------------------
def _find_browser():
    for base in (os.environ.get("ProgramFiles(x86)"), os.environ.get("ProgramFiles"), os.environ.get("LOCALAPPDATA")):
        if base:
            for rel in (("Microsoft", "Edge", "Application", "msedge.exe"), ("Google", "Chrome", "Application", "chrome.exe")):
                p = os.path.join(base, *rel)
                if os.path.isfile(p):
                    return p
    return None


def open_ui(url):
    exe = _find_browser()
    if exe:
        win = load_settings().get("window") or {}
        args = ["--window-size={},{}".format(max(1100, win.get("w", 1500)), max(700, win.get("h", 940)))]
        if "x" in win and -10000 < win["x"] < 10000 and -10000 < win.get("y", 0) < 10000:
            args.append("--window-position={},{}".format(win["x"], win["y"]))
        try:
            subprocess.Popen([exe, "--app=" + url] + args, creationflags=CREATE_NO_WINDOW)
            return
        except OSError:
            pass
    import webbrowser
    webbrowser.open(url)


def _post(info, path, payload):
    req = urllib.request.Request("http://127.0.0.1:{}{}".format(info["port"], path), data=json.dumps(payload).encode("utf-8"),
                                 headers={"X-Token": info["token"], "Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=3) as resp:
        return json.loads(resp.read().decode())


def existing_instance():
    try:
        with open(LOCK_FILE, "r", encoding="utf-8") as fh:
            info = json.load(fh)
        if not _post(info, "/api/ping", {}).get("ok"):
            return None
    except Exception:
        return None
    if info.get("build") != BUILD:
        try:
            _post(info, "/api/quit", {})
            time.sleep(1.0)
        except Exception:
            pass
        return None
    return info


def _parse_args(argv):
    no_browser = False
    want_port = DEFAULT_PORT
    files = []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--no-browser":
            no_browser = True
        elif a == "--port" and i + 1 < len(argv):
            i += 1
            try:
                want_port = int(argv[i])
            except ValueError:
                want_port = DEFAULT_PORT
        elif a.startswith("--port="):
            try:
                want_port = int(a.split("=", 1)[1])
            except ValueError:
                want_port = DEFAULT_PORT
        elif not a.startswith("--") and os.path.isfile(a):
            files.append(a)
        i += 1
    return no_browser, want_port, files


def main():
    global SERVER
    no_browser, want_port, files = _parse_args(sys.argv[1:])
    info = existing_instance()
    if info:
        if files:
            try:
                _post(info, "/api/queue", {"files": files})
            except Exception:
                pass
        if not no_browser:
            open_ui("http://127.0.0.1:{}/".format(info["port"]))
        return
    STATE["files"] = files
    try:
        SERVER = ThreadingHTTPServer(("127.0.0.1", want_port), Handler)
    except OSError:
        SERVER = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    SERVER.daemon_threads = True
    port = SERVER.server_address[1]
    url = "http://127.0.0.1:{}/".format(port)
    try:
        os.makedirs(DATA_DIR, exist_ok=True)
        with open(LOCK_FILE, "w", encoding="utf-8") as fh:
            json.dump({"port": port, "token": TOKEN, "pid": os.getpid(), "build": BUILD}, fh)
    except OSError:
        pass
    log("{} {} running at {}".format(APP, __version__, url))
    threading.Thread(target=watchdog, daemon=True).start()
    if not no_browser:
        threading.Timer(0.3, open_ui, args=(url,)).start()
    try:
        SERVER.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            with open(LOCK_FILE, "r", encoding="utf-8") as fh:
                if json.load(fh).get("pid") == os.getpid():
                    os.remove(LOCK_FILE)
        except Exception:
            pass
