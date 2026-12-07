# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mustafa Mohammedain
"""Build and validate dist/aerial_survey_flight_planner.zip from qgis_plugin/aerial_survey_flight_planner.

Usage:
    python tools/build_qgis_plugin.py             # build ZIP and show pre-flight checks
    python tools/build_qgis_plugin.py --strict    # fail on placeholder/noreply metadata or lint issues
    python tools/build_qgis_plugin.py --install   # also install into detected QGIS profile(s)
"""

import argparse
import ast
import configparser
import os
import shutil
import sys
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PLUGIN_SLUG = "aerial_survey_flight_planner"
PLUGIN_SRC = os.path.join(ROOT, "qgis_plugin", PLUGIN_SLUG)
DESKTOP_WEB_SRC = os.path.join(ROOT, "flightplanner", "web")
PLUGIN_WEB_DST = os.path.join(PLUGIN_SRC, "web")
DIST_DIR = os.path.join(ROOT, "dist")
ZIP_PATH = os.path.join(DIST_DIR, f"{PLUGIN_SLUG}.zip")

MAX_ZIP_BYTES = 25 * 1024 * 1024
DISALLOWED_BINARY_EXT = (".dll", ".so", ".dylib", ".exe", ".pyd", ".pyc", ".pyo")

REQUIRED_META = (
    "name",
    "qgisMinimumVersion",
    "qgisMaximumVersion",
    "description",
    "version",
    "author",
    "email",
    "about",
    "icon",
    "homepage",
    "repository",
    "tracker",
    "license",
)


def _check_security_rules(src_dir):
    """Static check matching Bandit B101 (assert), B110 (try/except/pass), and forbidden network imports."""
    issues = []
    forbidden = {"urllib", "urllib3", "requests", "http", "subprocess"}
    for dirpath, dirnames, filenames in os.walk(src_dir):
        dirnames[:] = [d for d in dirnames if d not in ("__pycache__", ".pytest_cache")]
        for fn in filenames:
            if not fn.endswith(".py"):
                continue
            full = os.path.join(dirpath, fn)
            with open(full, encoding="utf-8") as f:
                tree = ast.parse(f.read(), filename=full)
            rel = os.path.relpath(full, src_dir)
            for node in ast.walk(tree):
                if isinstance(node, ast.Assert):
                    issues.append(f"{rel}:{node.lineno} uses assert (Bandit B101)")
                elif isinstance(node, ast.ExceptHandler):
                    if len(node.body) == 1 and isinstance(node.body[0], ast.Pass):
                        issues.append(f"{rel}:{node.lineno} uses try/except/pass (Bandit B110)")
                elif isinstance(node, ast.Import):
                    for alias in node.names:
                        if alias.name.split(".")[0] in forbidden:
                            issues.append(f"{rel}:{node.lineno} imports restricted module {alias.name}")
                elif isinstance(node, ast.ImportFrom) and node.module:
                    if node.module.split(".")[0] in forbidden:
                        issues.append(f"{rel}:{node.lineno} imports from restricted module {node.module}")
    return issues


def validate_plugin(src_dir, strict=False):
    """Validate plugin structure and QGIS Plugins Repository rules."""
    meta_path = os.path.join(src_dir, "metadata.txt")
    if not os.path.isfile(meta_path):
        raise FileNotFoundError(f"Missing metadata.txt in {src_dir}")
    cp = configparser.ConfigParser()
    cp.read(meta_path, encoding="utf-8")
    if "general" not in cp:
        raise ValueError("metadata.txt missing [general] section")
    g = cp["general"]

    for key in REQUIRED_META:
        if not g.get(key, "").strip():
            raise ValueError(f"metadata.txt missing required field: {key}")

    icon_path = os.path.join(src_dir, g["icon"])
    if not os.path.isfile(icon_path):
        raise FileNotFoundError(f"Missing icon referenced in metadata.txt: {icon_path}")

    readme_path = os.path.join(src_dir, "README.md")
    if not os.path.isfile(readme_path):
        raise FileNotFoundError(f"Missing README.md in {src_dir}")

    license_path = os.path.join(src_dir, "LICENSE")
    if not os.path.isfile(license_path):
        raise FileNotFoundError(f"Missing LICENSE in {src_dir}")
    with open(license_path, encoding="utf-8") as f:
        lic_text = f.read()
    if len(lic_text) < 200 or ("MIT LICENSE" not in lic_text.upper() and "GNU GENERAL PUBLIC LICENSE" not in lic_text.upper()):
        raise ValueError("LICENSE does not appear to contain a valid open-source license text.")

    core_init = os.path.join(src_dir, "core", "__init__.py")
    if os.path.isfile(core_init):
        with open(core_init, encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=core_init)
        for node in tree.body:
            if isinstance(node, ast.Assign):
                for tgt in node.targets:
                    if isinstance(tgt, ast.Name) and tgt.id == "__version__" and isinstance(node.value, ast.Constant):
                        if str(node.value.value) != g["version"].strip():
                            raise ValueError(
                                f"Version mismatch: metadata.txt={g['version']!r} vs core/__init__.py={node.value.value!r}"
                            )

    for dirpath, dirnames, filenames in os.walk(src_dir):
        dirnames[:] = [d for d in dirnames if d not in ("__pycache__", ".pytest_cache")]
        for fn in filenames:
            low = fn.lower()
            if low.endswith((".pyc", ".pyo")):
                continue
            if low.endswith(DISALLOWED_BINARY_EXT):
                raise ValueError(f"Disallowed binary file inside plugin package: {os.path.join(dirpath, fn)}")

    sec_issues = _check_security_rules(src_dir)
    if sec_issues:
        raise ValueError("Security scan pre-check failed:\n  - " + "\n  - ".join(sec_issues))

    warnings = []
    for key in ("email", "homepage", "repository", "tracker"):
        val = g.get(key, "")
        if "example.com" in val.lower() or "<" in val or ">" in val:
            warnings.append(f"metadata.txt '{key}' still uses a placeholder value: {val}")
    email_val = g.get("email", "").lower()
    if "noreply.github.com" in email_val:
        warnings.append(
            "metadata.txt 'email' uses GitHub noreply; plugins.qgis.org sends a mandatory confirmation token to this address."
        )

    if strict and warnings:
        raise ValueError("Strict publish check failed:\n  - " + "\n  - ".join(warnings))

    return g["version"], warnings


def sync_web_assets(src_web_dir=DESKTOP_WEB_SRC, dst_web_dir=PLUGIN_WEB_DST):
    """Copy flightplanner/web assets into plugin/web and rewrite /web/ paths for QWebEngine file:// use."""
    if not os.path.isdir(src_web_dir):
        return 0
    if os.path.isdir(dst_web_dir):
        shutil.rmtree(dst_web_dir)
    shutil.copytree(src_web_dir, dst_web_dir)
    count = 0
    for dirpath, _, filenames in os.walk(dst_web_dir):
        for fn in filenames:
            count += 1
            if fn in ("index.html", "app.css", "app.js", "worker.js"):
                p = os.path.join(dirpath, fn)
                with open(p, encoding="utf-8") as f:
                    txt = f.read()
                txt = txt.replace("/web/", "./").replace('href="/favicon.svg"', 'href="./icon.svg"')
                with open(p, "w", encoding="utf-8", newline="\n") as f:
                    f.write(txt)
    return count


def build_zip(src_dir=PLUGIN_SRC, zip_path=ZIP_PATH, strict=False, sync_web=True):
    if sync_web and os.path.abspath(src_dir) == os.path.abspath(PLUGIN_SRC):
        sync_web_assets()
    version, warnings = validate_plugin(src_dir, strict=strict)
    os.makedirs(os.path.dirname(zip_path), exist_ok=True)
    parent = os.path.dirname(src_dir)
    top_name = os.path.basename(src_dir)
    count = 0
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
        for dirpath, dirnames, filenames in os.walk(src_dir):
            dirnames[:] = sorted(d for d in dirnames if d not in ("__pycache__", ".pytest_cache"))
            for fn in sorted(filenames):
                if fn.endswith((".pyc", ".pyo")):
                    continue
                full = os.path.join(dirpath, fn)
                arc = os.path.relpath(full, parent).replace("\\", "/")
                if not arc.startswith(top_name + "/"):
                    raise ValueError(f"Archive entry outside top-level folder '{top_name}/': {arc}")
                zf.write(full, arc)
                count += 1
    size = os.path.getsize(zip_path)
    if size > MAX_ZIP_BYTES:
        raise ValueError(f"Plugin archive exceeds 25 MB limit ({size} bytes)")
    return version, count, size, warnings


def install_to_profiles(src_dir=PLUGIN_SRC):
    candidates = []
    appdata = os.environ.get("APPDATA")
    if appdata:
        for base in ("QGIS/QGIS4/profiles", "QGIS/QGIS3/profiles"):
            p = os.path.join(appdata, base)
            if os.path.isdir(p):
                candidates.append(p)
    home = os.path.expanduser("~")
    for base in (".local/share/QGIS/QGIS4/profiles", ".local/share/QGIS/QGIS3/profiles"):
        p = os.path.join(home, base)
        if os.path.isdir(p):
            candidates.append(p)

    installed = []
    for root in candidates:
        for prof in sorted(os.listdir(root)):
            plug_dir = os.path.join(root, prof, "python", "plugins", os.path.basename(src_dir))
            if not os.path.isdir(os.path.dirname(os.path.dirname(plug_dir))):
                continue
            os.makedirs(os.path.dirname(plug_dir), exist_ok=True)
            shutil.copytree(
                src_dir, plug_dir, dirs_exist_ok=True,
                ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo", ".pytest_cache"),
            )
            installed.append(plug_dir)
    return installed


def main():
    ap = argparse.ArgumentParser(description="Build and validate the Aerial Survey Flight Planner QGIS plugin ZIP.")
    ap.add_argument("--strict", action="store_true", help="Fail if metadata.txt contains placeholders.")
    ap.add_argument("--install", action="store_true", help="Copy plugin into detected QGIS 3/4 user profile(s).")
    args = ap.parse_args()

    version, count, size, warnings = build_zip(strict=args.strict)
    print(f"Built {ZIP_PATH} (v{version}, {count} files, {size / 1024:.1f} KB)")
    for w in warnings:
        print(f"Warning: {w}")
    if args.install:
        targets = install_to_profiles()
        for t in targets:
            print(f"Installed to {t}")
        if not targets:
            print("No existing QGIS 3/4 profile directory found to install into.", file=sys.stderr)


if __name__ == "__main__":
    main()
