# STL Mesh Repair Guide (`admesh`)

Some original SketchUp-exported `.stl` files (such as `cad/sg90/files/coxa_l.stl`) contain minor non-manifold edges or mesh inconsistencies. Before slicing for 3D printing or converting `.stl` → `.step` in FreeCAD, you can batch-repair them with [`scripts/repair_models.sh`](../../scripts/repair_models.sh).

---

## 1. Prerequisite

Install `admesh` on Ubuntu / Debian:

```bash
sudo apt update && sudo apt install admesh
```

---

## 2. Usage

From the repository root:

```bash
# Show help & options
./scripts/repair_models.sh --help

# Repair all SG90 chassis STLs -> outputs to cad/sg90/repaired/
./scripts/repair_models.sh cad/sg90/files

# Repair all MG90 chassis STLs -> outputs to cad/mg90/repaired/
./scripts/repair_models.sh cad/mg90/files

# Optional: specify a custom output folder
./scripts/repair_models.sh cad/sg90/files /tmp/repaired_sg90
```

By default, repaired binary `.stl` files are written to a sibling `repaired/` folder next to the input directory (`cad/sg90/repaired/` or `cad/mg90/repaired/`), leaving the original source files untouched. Generated `cad/*/repaired/` directories are excluded from Git via `.gitignore`.
