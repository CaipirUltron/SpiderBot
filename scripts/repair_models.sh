#!/usr/bin/env bash
# Batch-repair all STL files in a folder using admesh.

set -euo pipefail

usage() {
    cat <<EOF
Usage: $(basename "$0") <input_folder> [output_folder]

Batch-repairs all .stl files inside <input_folder> using admesh (fixes
non-manifold edges, inverted normals, and mesh gaps from SketchUp/CAD exports)
and writes binary STL outputs.

Arguments:
  input_folder   Directory containing source .stl files (e.g. cad/sg90/files)
  output_folder  Optional destination directory. Defaults to a sibling
                 'repaired/' folder next to <input_folder>
                 (e.g. cad/sg90/repaired).

Options:
  -h, --help     Show this help message and exit

Examples:
  $(basename "$0") cad/sg90/files
  $(basename "$0") cad/mg90/files
  $(basename "$0") cad/sg90/files /tmp/repaired_sg90
EOF
}

if [[ $# -eq 1 && ( "$1" == "-h" || "$1" == "--help" ) ]]; then
    usage
    exit 0
fi

if [[ $# -lt 1 || $# -gt 2 ]]; then
    usage >&2
    exit 1
fi

if [[ ! -d "$1" ]]; then
    echo "Error: input folder not found: $1" >&2
    exit 1
fi

if ! command -v admesh >/dev/null 2>&1; then
    echo "Error: 'admesh' is not installed. Install it with: sudo apt install admesh" >&2
    exit 1
fi

input_dir="${1%/}"
output_dir="${2:-$(dirname "$input_dir")/repaired}"
mkdir -p "$output_dir"

shopt -s nullglob nocaseglob
stl_files=("$input_dir"/*.stl)

if [[ ${#stl_files[@]} -eq 0 ]]; then
    echo "No .stl files found in: $input_dir" >&2
    exit 1
fi

echo "Repairing ${#stl_files[@]} STL file(s): $input_dir -> $output_dir"
for f in "${stl_files[@]}"; do
    out_file="$output_dir/${f##*/}"
    echo "  -> ${f##*/}"
    admesh "$f" -b "$out_file" >/dev/null
done

echo "Done! Repaired files saved to: $output_dir"
