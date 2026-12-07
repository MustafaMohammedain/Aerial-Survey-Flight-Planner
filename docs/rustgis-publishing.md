# RustGIS Plugin Registry Publishing Guide

Everything needed to build, locally smoke-test, release, and submit **Aerial Survey Flight Planner** (`aerial-survey-flight-planner`) to the official [RustGIS Plugin Registry](https://plugins.rustgis.app/) ([opengeos/rustgis-plugins](https://github.com/opengeos/rustgis-plugins)).

---

## 1. Build & Validate the `.rgplugin` Package

Run the packager from the repository root:

```bash
python tools/build_rustgis_plugin.py
```

To also run the official `opengeos/rustgis-plugins` `scripts/build.py` manifest & process checks:

```bash
# Against a local checkout of opengeos/rustgis-plugins:
python tools/build_rustgis_plugin.py --registry-script "C:\Users\musta\rustgis-plugins\scripts\build.py"

# Or online from GitHub:
python tools/build_rustgis_plugin.py --registry-check
```

This writes two files into `dist/` (excluded from git via `.gitignore`):

- `dist/aerial-survey-flight-planner-1.0.1.rgplugin` — reproducible ZIP archive containing `plugin.json`, `main.py`, `rustgis_plugin.py`, `README.md`, `LICENSE`, and the self-contained pure-Python `fpcore/` modules (`engine.py`, `geometry.py`, `geodesy.py`, `crs.py`, `readers.py`, `writers.py`).
- `dist/aerial-survey-flight-planner.json` — ready-to-submit registry entry with the release URL, SHA-256 checksum, and categories (`["Vector", "Analysis", "Utilities"]`).

---

## 2. Local Testing Before Release

### Unit & JSON-Lines Protocol Suite
```bash
python -B -m unittest tests/test_rustgis_plugin.py -v
```

### Live Test in RustGIS Desktop
1. Open RustGIS Desktop → **Plugins › Plugin Manager › Settings › Install From File…** and select `dist/aerial-survey-flight-planner-1.0.1.rgplugin` (or choose **Add Plugin Folder…** and select `rustgis_plugin/`).
2. Because Aerial Survey Flight Planner uses **100% Python standard library**, RustGIS does not need to download any external `pip` packages.
3. Verify the **Aerial Survey Flight Planner** ribbon tab and **Tools › Plugins › Aerial Survey Flight Planner**:
   - **Map Workflow:** `Plan Active AOI`, `Inspect AOI Layer`, `Export DJI KML & CSV`, `Reload Last Plan`.
   - **Planning Tools:** `Plan Survey Mission`, `Plan Corridor / Route`, `Plan Mission from File`.
   - **Flight Check:** `Flight Calculator`, `Flight Check & GSD Calculator`.

### Headless Smoke Test (`rustgis-cli`)
```bash
rustgis-cli plugins install dist/aerial-survey-flight-planner-1.0.1.rgplugin
rustgis-cli run --sample --cmd info.commands --cmd plugin:aerial-survey-flight-planner/flight-calculator
rustgis-cli plugins uninstall aerial-survey-flight-planner
```

---

## 3. Publish a GitHub Release

1. Commit and push `rustgis_plugin/`, `tools/build_rustgis_plugin.py`, `tests/test_rustgis_plugin.py`, and `docs/rustgis-publishing.md` to `https://github.com/MustafaMohammedain/aerial-survey-flight-planner`.
2. Tag and verify the version matches `rustgis_plugin/plugin.json`:
   ```bash
   python tools/build_rustgis_plugin.py --tag v1.0.1
   git tag v1.0.1
   git push origin v1.0.0
   ```
3. Create GitHub Release **`v1.0.0`** and attach `dist/aerial-survey-flight-planner-1.0.1.rgplugin` (and optionally `dist/aerial-survey-flight-planner.json`).

---

## 4. Open the Pull Request on `opengeos/rustgis-plugins`

1. Fork [opengeos/rustgis-plugins](https://github.com/opengeos/rustgis-plugins).
2. Copy `dist/aerial-survey-flight-planner.json` into your fork as **`registry/aerial-survey-flight-planner.json`** (do **not** add plugin source code to `opengeos/rustgis-plugins`).
3. Verify the URL in `registry/aerial-survey-flight-planner.json` matches your published GitHub Release asset and the `sha256` matches `dist/aerial-survey-flight-planner-1.0.1.rgplugin`.
4. Open a Pull Request on `opengeos/rustgis-plugins`:
   - CI runs `scripts/build.py --check` and `scripts/smoke.py` in `rustgis-cli` (setting up Python 3.12 via `uv`).
   - Once merged, the package is mirrored at `packages.rustgis.app` and installable from **Plugins › Plugin Manager › Browse** and `rustgis-cli plugins get aerial-survey-flight-planner`.
