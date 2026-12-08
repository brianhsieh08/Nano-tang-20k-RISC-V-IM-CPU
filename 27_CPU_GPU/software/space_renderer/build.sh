#!/usr/bin/env bash
# Build every .cpp / .c file in this folder into space_renderer.hex for the FPGA CPU.
#
#   bash build.sh
#
# You don't need to edit this when you add files: any .cpp or .c next to this
# script is compiled automatically. Output: space_renderer.hex in this folder.
# Intermediate files go to ${OUT} (outside the project).
#
# Same rules as wolf3d/build.sh: RV32IM (hardware multiply/divide), no operating
# system, no standard library, no floating point hardware. If you accidentally
# use float, 64-bit divide, new/delete, iostream etc., step 4 stops with a list
# of the missing functions instead of producing a broken image.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SW="$(cd "$HERE/.." && pwd)"                         # software/ (for gpu.h)
# protocol.h is shared with the Arduino sketch: find it in any folder under
# 27_CPU_GPU/arduino/, so renaming the sketch folder doesn't break the build.
shopt -s nullglob
PROTOS=("$SW"/../arduino/*/protocol.h)
if (( ${#PROTOS[@]} > 1 )); then
    echo "ERROR: more than one protocol.h under arduino/, keep only one:" >&2
    printf '    %s\n' "${PROTOS[@]}" >&2
    exit 1
elif (( ${#PROTOS[@]} == 1 )); then
    ARDUINO="$(cd "$(dirname "${PROTOS[0]}")" && pwd)"
else
    ARDUINO="$HERE"     # none yet: fine until main.cpp includes it
fi
NAME=space_renderer
OUT="${OUT:-${TMPDIR:-/tmp}/${NAME}_build_$(id -u)}"
HEX="$HERE/$NAME.hex"

set +u
[[ -f "$HOME/tools/oss-cad-suite/environment" ]] && source "$HOME/tools/oss-cad-suite/environment"
set -u
for tool in riscv64-elf-gcc riscv64-elf-g++ riscv64-elf-objcopy riscv64-elf-objdump \
            riscv64-elf-nm python3; do
    command -v "$tool" >/dev/null 2>&1 || { echo "ERROR: missing $tool" >&2; exit 1; }
done

rm -rf "$OUT"; mkdir -p "$OUT"

# models/*.obj -> mesh_data.h (names and order come from the MeshId enum in protocol.h)
if [[ -d "$HERE/models" ]]; then
    echo "=== 0/5: convert models ==="
    if (( ${#PROTOS[@]} != 1 )); then
        echo "ERROR: models/ needs exactly one protocol.h under arduino/ (for the mesh names)" >&2; exit 1
    fi
    python3 "$SW/../tools/obj_to_header.py" "$HERE/models" "${PROTOS[0]}" "$HERE/mesh_data.h"
fi

ARCH="-march=rv32im_zicsr -mabi=ilp32"
COMMON="-O2 -ffreestanding -fno-tree-loop-distribute-patterns
        -fno-pic -fno-pie -msmall-data-limit=0
        -fno-asynchronous-unwind-tables -fno-unwind-tables
        -Wall -Wextra -Wno-unused-parameter
        -I$SW -I$HERE -I$ARDUINO"
CXXONLY="-std=c++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics"

shopt -s nullglob
SOURCES=("$HERE"/*.cpp "$HERE"/*.c)
if (( ${#SOURCES[@]} == 0 )); then
    echo "ERROR: no .cpp or .c files in $HERE" >&2; exit 1
fi

echo "=== 1/5: compile ==="
OBJS=("$OUT/start.o")
riscv64-elf-gcc $ARCH -c "$HERE/start.S" -o "$OUT/start.o"
for src in "${SOURCES[@]}"; do
    base="$(basename "$src")"; obj="$OUT/${base%.*}.o"
    echo "    $base"
    if [[ "$src" == *.cpp ]]; then
        # shellcheck disable=SC2086
        riscv64-elf-g++ $ARCH $COMMON $CXXONLY -c "$src" -o "$obj"
    else
        # shellcheck disable=SC2086
        riscv64-elf-gcc $ARCH $COMMON -std=c11 -c "$src" -o "$obj"
    fi
    OBJS+=("$obj")
done

explain_missing() {
    cat >&2 <<'EOF'
  Usual causes:
    __addsf3 __mulsf3 __divsf3 __floatsisf ... -> float/double used; switch to fixed point integers
    __divdi3 __udivdi3 __moddi3                -> 64-bit (long long / int64_t) divide or modulo
    operator new / delete, malloc              -> no heap; use fixed-size arrays
    std::cout, printf, strlen ...              -> no standard library; send bytes on the UART
EOF
}

echo "=== 2/5: link (start address 0x0008_0000) ==="
if ! riscv64-elf-g++ $ARCH -nostdlib -nostartfiles -fno-pic -fno-pie \
        -Wl,-T,"$HERE/link.ld" -Wl,--no-relax -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
        -o "$OUT/$NAME.elf" "${OBJS[@]}" 2> "$OUT/link.log"; then
    if grep -q "undefined reference" "$OUT/link.log"; then
        echo "ERROR: your code needs functions that don't exist on the FPGA:" >&2
        grep -o "undefined reference to \`[^']*'" "$OUT/link.log" | sort -u |
            sed "s/undefined reference to \`\(.*\)'/    \1/" >&2
        grep -E "in function" "$OUT/link.log" | sed 's|.*/||; s/^/    used in: /' | sort -u >&2
        explain_missing
    else
        cat "$OUT/link.log" >&2
    fi
    exit 1
fi

echo "=== 3/5: check the entry point ==="
entry="$(riscv64-elf-nm "$OUT/$NAME.elf" | awk '$3 == "_start" { print $1 }')"
if [[ -z "$entry" ]] || (( 16#$entry != 0x80000 )); then
    echo "ERROR: _start must be at 0x00080000 (got '${entry:-none}')" >&2; exit 1
fi

echo "=== 4/5: check for things the FPGA can't run ==="
undef="$(riscv64-elf-nm -u "$OUT/$NAME.elf" | awk '{print $2}')"
if [[ -n "$undef" ]]; then
    echo "ERROR: your code needs functions that don't exist on the FPGA:" >&2
    echo "$undef" | riscv64-elf-c++filt | sed 's/^/    /' >&2
    explain_missing
    exit 1
fi
n_m="$(riscv64-elf-objdump -d "$OUT/$NAME.elf" |
      grep -cE "[[:space:]](mul|mulh|mulhsu|mulhu|div|divu|rem|remu)[[:space:]]" || true)"
echo "    ok ($n_m hardware multiply/divide instructions)"

echo "=== 5/5: make the .hex the loader sends ==="
riscv64-elf-objcopy -O binary --only-section=.text "$OUT/$NAME.elf" "$OUT/$NAME.bin"
python3 - "$OUT/$NAME.bin" "$HEX" <<'PY'
import sys
from pathlib import Path
data = Path(sys.argv[1]).read_bytes()
data += b"\x00" * ((-len(data)) % 4)
MAX = 0x0007_8000                                   # loader limit, 480 KiB
if not data:            sys.exit("ERROR: empty image")
if len(data) > MAX:     sys.exit(f"ERROR: image is {len(data)} bytes, limit {MAX}")
words = [f"{int.from_bytes(data[i:i+4], 'little'):08x}" for i in range(0, len(data), 4)]
Path(sys.argv[2]).write_text("\n".join(words) + "\n")
print(f"    {Path(sys.argv[2]).name}: {len(data)} bytes "
      f"(~{len(data) / 11520:.1f} s to load over USB serial)")
PY
echo "done: $HEX"
