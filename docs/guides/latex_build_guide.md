# LaTeX Diagram Build Guide (CMake)

All technical LaTeX diagrams (`docs/diagrams/*.tex`) are compiled via [`CMakeLists.txt`](../../CMakeLists.txt). Intermediate compilation artifacts (`.aux`, `.log`, `.fls`, etc.) stay isolated inside `build/`, while the final compiled PDFs are placed in `docs/diagrams/` (both `build/` and compiled PDFs are excluded from Git via `.gitignore`).

---

## 1. Prerequisites

On Ubuntu / Debian:

```bash
sudo apt update
sudo apt install cmake make texlive-latex-base texlive-latex-recommended texlive-pictures texlive-fonts-recommended
```

---

## 2. Building the PDFs

From the repository root:

```bash
cmake -B build && cmake --build build
```

*(Classic `make` alternative:)*

```bash
mkdir -p build && cd build
cmake ..
make
```

The final PDFs are written to:
* `docs/diagrams/electrical_connection_diagrams.pdf`
* `docs/diagrams/kinematic_diagrams_body_4_legs_and_single_leg.pdf`

*(All auxiliary `.aux`, `.log`, and build metadata stay inside `build/`.)*

---

## 3. Cleaning Build Artifacts

### Standard Clean (`clean`)
Removes compiled PDFs and LaTeX auxiliary files (`.aux`, `.log`, `.out`, `.synctex.gz`, `.fls`, `.fdb_latexmk`, etc.) for all registered documents across `build/`, `docs/diagrams/`, and the repository root:

```bash
cmake --build build --target clean
# or:
make -C build clean
```

### Deep Clean (`clean-all`)
Also removes any stray LaTeX / TeXstudio artifacts left anywhere in `docs/diagrams/` or the project root (handy if someone opened a `.tex` file directly in TeXstudio):

```bash
cmake --build build --target clean-all
# or:
make -C build clean-all
```

### Remove the Entire `build/` Folder
```bash
rm -rf build
```

---

## 4. Adding a New `.tex` Document

Add the filename (under `docs/diagrams/`) to `TEX_FILES` in [`CMakeLists.txt`](../../CMakeLists.txt):

```cmake
set(TEX_FILES
    electrical_connection_diagrams.tex
    kinematic_diagrams_body_4_legs_and_single_leg.tex
    new_diagram.tex
)
```

Then run `cmake -B build && cmake --build build`.
