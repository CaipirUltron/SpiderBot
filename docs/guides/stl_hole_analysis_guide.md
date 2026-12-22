# STL Screw-Hole Detection Script Guide

This guide explains how to run [`scripts/analyze_stl_holes.py`](../../scripts/analyze_stl_holes.py) from the terminal to inspect 3D-printed `.stl` chassis parts, measure exact cylindrical hole diameters and wall thicknesses, and regenerate annotated orthographic verification plots (ignored by Git via `.gitignore`).

---

## 1. Prerequisites

Python 3 with standard scientific packages:

```bash
pip install numpy scipy matplotlib
```

*(On Ubuntu/Debian, you can also install system packages via `sudo apt install python3-numpy python3-scipy python3-matplotlib`.)*

---

## 2. Usage

Run from the repository root:

### Analyze all **SG90** chassis parts
```bash
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/sg90 cad/sg90/files/*.stl
```

### Analyze all **MG90** chassis parts
```bash
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/mg90 cad/mg90/files/*.stl
```

### Analyze specific part(s)
```bash
python3 scripts/analyze_stl_holes.py cad/sg90/files/tibia_l.stl cad/sg90/files/tibia_r.stl
```

---

## 3. CLI Options

| Flag | Default | Description |
| :--- | :--- | :--- |
| `--plot-dir <dir>` | `scripts/plots` | Output directory for annotated orthographic PNG plots (`XY`, `XZ`, `YZ`). |
| `--max-diam <mm>` | `12.0` | Maximum cylindrical hole diameter (mm) to report. Lower to e.g. `--max-diam 4.5` to hide larger servo-horn/pivot sockets (`Ø 6.0 mm`, `Ø 7.5 mm`). |

Example filtering for screw holes only:

```bash
python3 scripts/analyze_stl_holes.py --max-diam 4.5 --plot-dir scripts/plots/sg90 cad/sg90/files/*.stl
```

---

## 4. Interpreting Output

For each `.stl` file, the script prints:
* **Triangle count and bounding box (`X × Y × Z` mm)**.
* **Candidate axes discovered automatically** via area-weighted planar face normals + PCA (works even if a part was exported rotated off the world `X/Y/Z` axes).
* **Detected cylindrical holes:**
  * `Ø`: nominal CAD diameter (mm) and inscribed polygon diameter.
  * `Prof`: wall thickness / hole depth (mm).
  * `Eixo` & `Centro`: 3D axis unit vector and midpoint.
  * `Circ` & `RMS`: circle-fit quality metrics (clean holes have `Circ ≈ 0.99+` and `RMS < 0.01 mm`).
  * `Sugestão`: initial metric screw mapping accounting for typical FDM PLA hole shrinkage (`~0.15–0.30 mm`).

The generated plots in `scripts/plots/<chassis>/*_holes.png` highlight every detected hole in red across all three orthographic views for quick visual verification.

---

## 5. Consolidated Results

The complete fastener BOM and part-by-part measurements for both chassis (SG90 and MG90) are documented in [`docs/04_fasteners_and_stl_analysis.md`](../04_fasteners_and_stl_analysis.md).
