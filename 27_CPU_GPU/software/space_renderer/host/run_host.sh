#!/usr/bin/env bash
# PC test of the space renderer: rotations, packets, screenshots, fuzz (host_test.cpp).
#
#   bash run_host.sh [OUTDIR]     screenshots go to OUTDIR (default: $TMPDIR/space_renderer_host)
#
# Two passes: -O2, then again under AddressSanitizer + UBSan, which catch
# out-of-bounds arrays and any int32 overflow in the fixed-point maths.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$(cd "$HERE/.." && pwd)"
SW="$(cd "$SRC/.." && pwd)"
OUT="${1:-${TMPDIR:-/tmp}/space_renderer_host}"
CXX="${CXX:-g++}"
mkdir -p "$OUT" "$OUT/san"

shopt -s nullglob
PROTOS=("$SW"/../arduino/*/protocol.h)
ARDUINO="$(cd "$(dirname "${PROTOS[0]}")" && pwd)"

# models -> mesh_data.h, same as build.sh
python3 "$SW/../tools/obj_to_header.py" "$SRC/models" "${PROTOS[0]}" "$SRC/mesh_data.h" >/dev/null

FILES=("$HERE/host_test.cpp" "$HERE/host_gpu.cpp")
FLAGS=(-std=c++17 -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers
       -I"$SRC" -I"$ARDUINO")

"$CXX" "${FLAGS[@]}" -O2 -o "$OUT/host" "${FILES[@]}"
"$OUT/host" "$OUT"

echo "--- second pass: address + undefined-behaviour sanitizers ---"
"$CXX" "${FLAGS[@]}" -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
      -o "$OUT/host_san" "${FILES[@]}"
ASAN_OPTIONS=detect_leaks=0 "$OUT/host_san" "$OUT/san" >/dev/null 2>"$OUT/san.err" || {
    cat "$OUT/san.err"; echo "sanitizer pass FAILED"; exit 1; }
echo "sanitizer pass clean"
echo "screenshots: $OUT"
