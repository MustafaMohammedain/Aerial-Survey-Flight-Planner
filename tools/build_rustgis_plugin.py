#!/usr/bin/env python3
"""Build and validate dist/aerial-survey-flight-planner-<version>.rgplugin for the RustGIS plugin registry.

Usage:
    python tools/build_rustgis_plugin.py                    # validate and build .rgplugin + registry JSON
    python tools/build_rustgis_plugin.py --tag v1.0.0       # verify git release tag matches plugin.json
    python tools/build_rustgis_plugin.py --registry-script PATH
                                                            # run local opengeos/rustgis-plugins scripts/build.py checks
    python tools/build_rustgis_plugin.py --registry-check   # fetch and run opengeos/rustgis-plugins build.py online
    python tools/build_rustgis_plugin.py --install-dir DIR  # unpack into a local RustGIS plugins folder
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import io
import json
import os
import re
import shutil
import sys
import urllib.request
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PLUGIN_SRC = ROOT / "rustgis_plugin"
APP_CORE_SRC = ROOT / "flightplanner"
QGIS_CORE_SRC = ROOT / "qgis_plugin" / "aerial_survey_flight_planner" / "core"
DIST_DIR = ROOT / "dist"

DEFAULT_CATEGORIES = ["Vector", "Analysis", "Utilities"]

BUILD_PY_URL = "https://raw.githubusercontent.com/opengeos/rustgis-plugins/main/scripts/build.py"
ZIP_TIME = (2026, 1, 1, 0, 0, 0)
SKIP_RE = re.compile(r"(^|/)(__pycache__|\.pytest_cache|\.ruff_cache|\.venv|\.DS_Store)(/|$)|\.py[co]$")
DISALLOWED_BINARY_EXT = (".dll", ".so", ".dylib", ".exe", ".pyd", ".pyc", ".pyo")

# Validation rules mirrored from opengeos/rustgis-plugins scripts/build.py
ID_RE = re.compile(r"^[a-z][a-z0-9-]{0,63}$")
VERSION_RE = re.compile(r"^\d+\.\d+\.\d+$")
EXTENSION_RE = re.compile(r"^[A-Za-z0-9]{1,16}$")
PYTHON_VERSION_RE = re.compile(r"^3\.\d{1,3}(\.\d{1,3})?$", re.ASCII)
PERMISSIONS = {"edit", "files", "network"}
PARAM_KINDS = {
    "layer", "vectorLayer", "polygonLayer", "pointLayer", "field", "numericField",
    "number", "text", "choice", "bool", "file",
}
FORM_KINDS = PARAM_KINDS | {"rasterLayer", "table"} - {"file"}
CATEGORIES = {
    "Analysis", "Basemaps", "Cartography", "Data", "Editing", "Example", "Hydrology",
    "Imagery", "Raster", "Sampling", "Terrain", "Utilities", "Vector", "Visualization",
}
RUN_PLATFORMS = {"windows", "macos", "linux", "default"}
PYTHONS = {"python", "python3", "python.exe"}
RESERVED_TABS = {
    "project", "map", "insert", "analysis", "view", "edit", "imagery", "share", "plugins",
    "help", "feature layer", "labeling", "data", "raster layer", "raster data", "layout",
}
MAX_PACKAGE = 64 * 1024 * 1024
MAX_ENTRIES = 4096
MAX_UNPACKED = 1024 * 1024 * 1024
MAX_MANIFEST = 512 * 1024
MAX_COMMANDS = 64
MAX_TOOLS = 64
MAX_TOOL_PARAMS = 32
MAX_CHOICES = 64
MAX_RUN_ARGS = 64
MAX_TEXT = 2000

CORE_SOURCES: dict[str, Path] = {
    "fpcore/geodesy.py": QGIS_CORE_SRC / "geodesy.py",
    "fpcore/geometry.py": QGIS_CORE_SRC / "geometry.py",
    "fpcore/engine.py": QGIS_CORE_SRC / "engine.py",
    "fpcore/crs.py": APP_CORE_SRC / "crs.py",
    "fpcore/readers.py": APP_CORE_SRC / "readers.py",
    "fpcore/writers.py": APP_CORE_SRC / "writers.py",
    "fpcore/wpml.py": APP_CORE_SRC / "wpml.py",
    "fpcore/overlap.py": APP_CORE_SRC / "overlap.py",
}


def _read_app_version(app_dir: Path = APP_CORE_SRC) -> str | None:
    init_file = app_dir / "__init__.py"
    if not init_file.is_file():
        return None
    m = re.search(r'__version__\s*=\s*["\']([^"\']+)["\']', init_file.read_text(encoding="utf-8"))
    return m.group(1) if m else None


def collect_package_entries(
    plugin_dir: Path = PLUGIN_SRC,
    license_path: Path | None = None,
    version: str = "1.0.0",
) -> dict[str, bytes]:
    """Return a sorted mapping of archive entry path -> exact file bytes."""
    entries: dict[str, bytes] = {}
    for src in sorted(plugin_dir.rglob("*")):
        if not src.is_file():
            continue
        rel = src.relative_to(plugin_dir).as_posix()
        if SKIP_RE.search(rel):
            continue
        if src.name.lower().endswith(DISALLOWED_BINARY_EXT):
            raise ValueError(f"Disallowed binary file in package: {rel}")
        entries[rel] = src.read_bytes()

    for rel, src in CORE_SOURCES.items():
        if not src.is_file():
            raise FileNotFoundError(f"Missing core module required for package: {src}")
        entries[rel] = src.read_bytes()

    entries["fpcore/__init__.py"] = (
        '"""Self-contained pure-Python Aerial Survey Flight Planner core for RustGIS."""\n'
        'APP_NAME = "Aerial Survey Flight Planner"\n'
        f'__version__ = "{version}"\n'
    ).encode("utf-8")

    lic = license_path if license_path is not None else ROOT / "LICENSE"
    if "LICENSE" not in entries:
        if not lic.is_file():
            raise FileNotFoundError(f"Missing LICENSE file: {lic}")
        entries["LICENSE"] = lic.read_bytes()

    return dict(sorted(entries.items()))


def validate_manifest(
    manifest: dict,
    files: set[str],
    *,
    tag: str | None = None,
    app_version: str | None = None,
    categories: list[str] | None = None,
) -> list[str]:
    """Validate plugin.json and package contents against RustGIS registry rules."""
    problems: list[str] = []

    pid = manifest.get("id", "")
    name = manifest.get("name", "")
    version = manifest.get("version", "")
    if not isinstance(pid, str) or not ID_RE.match(pid):
        problems.append(f"invalid id '{pid}' (must match {ID_RE.pattern})")
    if not isinstance(name, str) or not name.strip():
        problems.append("name must be a non-empty string")
    if not isinstance(version, str) or not VERSION_RE.match(version):
        problems.append(f"version '{version}' must look like 1.0.0")
    if app_version and version != app_version:
        problems.append(f"plugin.json version '{version}' does not match flightplanner/__init__.py '{app_version}'")
    if tag and tag.removeprefix("v") != version:
        problems.append(f"tag '{tag}' does not match plugin.json version '{version}' (expected v{version})")

    if manifest.get("abi", 1) != 1:
        problems.append(f"abi must be 1, got {manifest.get('abi')!r}")

    homepage = manifest.get("homepage", "")
    if homepage and (not isinstance(homepage, str) or not homepage.startswith("https://")):
        problems.append(f"homepage must start with 'https://', got {homepage!r}")

    perms = manifest.get("permissions", [])
    if not isinstance(perms, list) or not all(isinstance(p, str) and p in PERMISSIONS for p in perms):
        problems.append(f"permissions must be a subset of {sorted(PERMISSIONS)}")
    perm_set = set(perms) if isinstance(perms, list) else set()

    if manifest.get("runtime", "wasm") != "process":
        problems.append(f"expected runtime 'process', got {manifest.get('runtime')!r}")
    if "entry" in manifest:
        problems.append("process plugins must not set 'entry'")

    run = manifest.get("run")
    if isinstance(run, dict):
        if not run or not set(run) <= RUN_PLATFORMS:
            problems.append(f"run dict keys must be a subset of {sorted(RUN_PLATFORMS)}")
        argvs = list(run.values())
    else:
        argvs = [run]

    uses_python = False
    for argv in argvs:
        if (
            not isinstance(argv, list)
            or not argv
            or len(argv) > MAX_RUN_ARGS
            or not all(isinstance(a, str) and a and len(a) <= MAX_TEXT and "\0" not in a for a in argv)
        ):
            problems.append('run must be a non-empty argv list like ["python", "main.py"]')
            continue
        prog = argv[0]
        if os.path.isabs(prog) or ":" in prog:
            problems.append(f"run executable must not be an absolute/drive path: {prog!r}")
        if prog in PYTHONS:
            uses_python = True
            if len(argv) >= 2 and (argv[1].endswith(".py") or "/" in argv[1]):
                if argv[1] not in files:
                    problems.append(f"run script '{argv[1]}' is missing from package")

    py_cfg = manifest.get("python")
    if py_cfg is not None:
        if not isinstance(py_cfg, dict):
            problems.append("python must be an object")
        else:
            py_ver = str(py_cfg.get("version", "3.12"))
            if not PYTHON_VERSION_RE.match(py_ver):
                problems.append(f"invalid python.version '{py_ver}'")
            req_file = py_cfg.get("requirements", "")
            if not isinstance(req_file, str):
                problems.append("python.requirements must be a string path")
            elif req_file and req_file not in files:
                problems.append(f"python.requirements '{req_file}' is missing from package")
            if not uses_python:
                problems.append("python declared in manifest, but run does not invoke python")

    commands = manifest.get("commands") or []
    tools = manifest.get("tools") or []
    if not commands and not tools:
        problems.append("manifest must declare at least one command or tool")
    if len(commands) > MAX_COMMANDS:
        problems.append(f"manifest has {len(commands)} commands (limit {MAX_COMMANDS})")
    if len(tools) > MAX_TOOLS:
        problems.append(f"manifest has {len(tools)} tools (limit {MAX_TOOLS})")

    cmd_ids: set[str] = set()
    for c in commands:
        cid = c.get("id", "")
        if not isinstance(cid, str) or not ID_RE.match(cid):
            problems.append(f"invalid command id '{cid}'")
        elif cid in cmd_ids:
            problems.append(f"duplicate command id '{cid}'")
        else:
            cmd_ids.add(cid)
        if not c.get("label"):
            problems.append(f"command '{cid}' missing label")
        for f in c.get("form") or []:
            fkind = f.get("kind")
            if fkind not in FORM_KINDS:
                problems.append(f"command '{cid}' form param '{f.get('name')}' has invalid kind '{fkind}'")

    tool_ids: set[str] = set()
    for t in tools:
        tid = t.get("id", "")
        if not isinstance(tid, str) or not ID_RE.match(tid):
            problems.append(f"invalid tool id '{tid}'")
        elif tid in tool_ids:
            problems.append(f"duplicate tool id '{tid}'")
        else:
            tool_ids.add(tid)
        if not t.get("name"):
            problems.append(f"tool '{tid}' missing name")
        tparams = t.get("params") or []
        if len(tparams) > MAX_TOOL_PARAMS:
            problems.append(f"tool '{tid}' has {len(tparams)} params (limit {MAX_TOOL_PARAMS})")
        for p in tparams:
            pkind = p.get("kind")
            pname = p.get("name", "")
            if pkind not in PARAM_KINDS:
                problems.append(f"tool '{tid}' param '{pname}' has invalid kind '{pkind}'")
            if pkind == "file":
                if "files" not in perm_set:
                    problems.append(f"tool '{tid}' param '{pname}' uses kind 'file' without 'files' permission")
                exts = p.get("extensions", [])
                if not isinstance(exts, list) or len(exts) > 16:
                    problems.append(f"tool '{tid}' param '{pname}' extensions must be a list of <= 16 items")
                else:
                    for ext in exts:
                        if not isinstance(ext, str) or not EXTENSION_RE.match(ext):
                            problems.append(
                                f"tool '{tid}' param '{pname}' invalid extension '{ext}' "
                                "(must be 1-16 alphanumerics with no leading dot)"
                            )
            if pkind == "choice":
                choices = p.get("choices")
                if not isinstance(choices, list) or not (1 <= len(choices) <= MAX_CHOICES):
                    problems.append(f"tool '{tid}' param '{pname}' choices must have 1-{MAX_CHOICES} items")
                elif "default" in p and p["default"] not in choices:
                    problems.append(f"tool '{tid}' param '{pname}' default {p['default']!r} not in choices")

    tab = manifest.get("tab")
    if tab is not None:
        tlabel = tab.get("label", "")
        if not isinstance(tlabel, str) or not (1 <= len(tlabel) <= 32) or "\n" in tlabel:
            problems.append(f"tab.label must be 1-32 chars with no newline, got {tlabel!r}")
        elif tlabel.lower() in RESERVED_TABS:
            problems.append(f"tab.label '{tlabel}' conflicts with a reserved RustGIS tab name")
        groups = tab.get("groups") or []
        if not (1 <= len(groups) <= 8):
            problems.append("tab.groups must contain 1-8 groups")
        for g in groups:
            if not g.get("label"):
                problems.append("tab group missing label")
            items = g.get("items") or []
            if not (1 <= len(items) <= 16):
                problems.append(f"tab group '{g.get('label')}' must contain 1-16 items")
            for item in items:
                if isinstance(item, dict):
                    sub = item.get("items") or []
                    if not item.get("menu") or not (1 <= len(sub) <= 32):
                        problems.append(f"invalid menu in tab group '{g.get('label')}'")
                    check_refs = sub
                else:
                    check_refs = [item]
                for ref in check_refs:
                    if isinstance(ref, str) and ref.startswith("tool:"):
                        if ref[5:] not in tool_ids:
                            problems.append(f"tab references unknown tool '{ref}'")
                    elif ref == "panel":
                        if not isinstance(manifest.get("panel"), dict):
                            problems.append("tab references 'panel', but no panel is declared")
                    elif ref not in cmd_ids:
                        problems.append(f"tab references unknown command '{ref}'")

    if "LICENSE" not in files:
        problems.append("LICENSE file is missing from package")

    if categories is not None:
        if not (1 <= len(categories) <= 4) or not set(categories) <= CATEGORIES:
            problems.append(f"categories must be 1-4 items from {sorted(CATEGORIES)}")

    return problems


def run_registry_script_checks(script_path: Path, pkg_bytes: bytes, manifest: dict) -> list[str]:
    """Run opengeos/rustgis-plugins scripts/build.py checks directly against a built package."""
    spec = importlib.util.spec_from_file_location("registry_build", script_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load registry build script: {script_path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    where = f"{manifest.get('id', '')} {manifest.get('version', '')}"
    module.problems.clear()
    module.check_manifest(manifest, where)
    for fn_name in ("check_tab", "check_panel"):
        if hasattr(module, fn_name):
            getattr(module, fn_name)(manifest, where)
    if hasattr(module, "check_process") and manifest.get("runtime") == "process":
        module.check_process(pkg_bytes, manifest, where)
    found = list(module.problems)
    module.problems.clear()
    return found


def run_online_registry_checks(pkg_bytes: bytes, manifest: dict) -> list[str]:
    """Download and run opengeos/rustgis-plugins scripts/build.py checks."""
    cache = DIST_DIR / ".registry-build.py"
    with urllib.request.urlopen(BUILD_PY_URL, timeout=30) as resp:
        DIST_DIR.mkdir(exist_ok=True)
        cache.write_bytes(resp.read())
    return run_registry_script_checks(cache, pkg_bytes, manifest)


def build_package(
    plugin_dir: Path = PLUGIN_SRC,
    dist_dir: Path = DIST_DIR,
    *,
    tag: str | None = None,
    url: str | None = None,
    categories: list[str] | None = None,
    registry_check: bool = False,
    registry_script: Path | None = None,
) -> tuple[Path, Path, str, int, list[str]]:
    """Validate and build dist/<id>-<version>.rgplugin and dist/<id>.json."""
    manifest_path = plugin_dir / "plugin.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"Missing plugin.json in {plugin_dir}")
    manifest_bytes = manifest_path.read_bytes()
    if len(manifest_bytes) > MAX_MANIFEST:
        raise ValueError(f"plugin.json exceeds {MAX_MANIFEST} bytes")
    manifest = json.loads(manifest_bytes.decode("utf-8"))

    version = str(manifest.get("version", "1.0.0"))
    entries = collect_package_entries(plugin_dir, version=version)

    cats = list(categories) if categories is not None else list(DEFAULT_CATEGORIES)
    problems = validate_manifest(
        manifest,
        set(entries),
        tag=tag,
        app_version=_read_app_version(),
        categories=cats,
    )

    if len(entries) > MAX_ENTRIES:
        problems.append(f"package has {len(entries)} entries (limit {MAX_ENTRIES})")
    unpacked_bytes = sum(len(raw) for raw in entries.values())
    if unpacked_bytes > MAX_UNPACKED:
        problems.append(f"unpacked size {unpacked_bytes:,} exceeds 1 GiB limit")

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        for rel, raw in entries.items():
            info = zipfile.ZipInfo(rel, ZIP_TIME)
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            zf.writestr(info, raw)

    data = buf.getvalue()
    if len(data) > MAX_PACKAGE:
        problems.append(f"Package size {len(data):,} exceeds 64 MiB limit")

    if registry_script is not None:
        problems.extend(run_registry_script_checks(registry_script, data, manifest))
    elif registry_check:
        problems.extend(run_online_registry_checks(data, manifest))

    if problems:
        raise ValueError("Validation failed:\n  - " + "\n  - ".join(problems))

    pid = manifest["id"]
    pkg_name = f"{pid}-{version}.rgplugin"
    dist_dir.mkdir(parents=True, exist_ok=True)
    pkg_path = dist_dir / pkg_name
    pkg_path.write_bytes(data)

    sha = hashlib.sha256(data).hexdigest()
    repo = os.environ.get("GITHUB_REPOSITORY")
    homepage = manifest.get("homepage", "")
    if not repo and re.match(r"^https://github\.com/[^/]+/[^/]+$", homepage):
        repo = homepage.removeprefix("https://github.com/")
    pkg_url = url or (
        f"https://github.com/{repo}/releases/download/v{version}/{pkg_name}"
        if repo
        else f"https://github.com/<your-username>/aerial-survey-flight-planner/releases/download/v{version}/{pkg_name}"
    )

    registry_entry = {
        "id": pid,
        "source": {
            "url": pkg_url,
            "sha256": sha,
        },
        "categories": cats,
    }
    entry_path = dist_dir / f"{pid}.json"
    entry_path.write_text(json.dumps(registry_entry, indent=2) + "\n", encoding="utf-8")

    return pkg_path, entry_path, sha, len(data), sorted(entries)


def unpack_to_dir(pkg_path: Path, install_dir: Path, plugin_id: str) -> Path:
    """Unpack a built .rgplugin into <install_dir>/<plugin_id> for local desktop testing."""
    dst = install_dir / plugin_id
    if dst.exists():
        shutil.rmtree(dst)
    dst.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(pkg_path) as zf:
        zf.extractall(dst)
    return dst


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Build and validate the Aerial Survey Flight Planner RustGIS .rgplugin archive.")
    ap.add_argument("--tag", help="Git release tag (e.g. v1.0.0) that must match plugin.json version.")
    ap.add_argument("--url", help="Override package download URL written into dist/<id>.json.")
    ap.add_argument("--registry-script", help="Path to a local opengeos/rustgis-plugins scripts/build.py.")
    ap.add_argument(
        "--registry-check",
        action="store_true",
        help="Also fetch and run opengeos/rustgis-plugins scripts/build.py checks (requires internet).",
    )
    ap.add_argument(
        "--install-dir",
        help="Unpack the built plugin into <DIR>/aerial-survey-flight-planner for local RustGIS testing.",
    )
    args = ap.parse_args(argv)

    try:
        pkg_path, entry_path, sha, size, names = build_package(
            tag=args.tag,
            url=args.url,
            registry_check=args.registry_check,
            registry_script=Path(args.registry_script) if args.registry_script else None,
        )
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    print(f"Built {pkg_path} ({size:,} bytes, {len(names)} files)")
    print(f"SHA-256: {sha}")
    print(f"Files:   {', '.join(names)}")
    print(f"Entry:   {entry_path}")

    if args.install_dir:
        manifest = json.loads((PLUGIN_SRC / "plugin.json").read_text(encoding="utf-8"))
        dst = unpack_to_dir(pkg_path, Path(args.install_dir).expanduser(), manifest["id"])
        print(f"Unpacked to {dst}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
