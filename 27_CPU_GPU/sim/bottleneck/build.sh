#!/usr/bin/env bash
# Build the tb_bottleneck workload into a $readmemh image.
#
#   ./build.sh                      # FRAMES=3, hex next to this script
#   FRAMES=8 OUT=$TMPDIR/rc ./build.sh
#   HEX=/tmp/x.hex FRAMES=2 ./build.sh
#
# Same toolchain and layout as software/wolf3d/build.sh:
#   - linked at CPU 0x0008_0000 (the BRAM stub at 0x0 jumps there)
#   - rv32im_zicsr, ilp32, freestanding, no libgcc
#   - .rodata/.data live inside .text, so objcopy --only-section=.text is
#     the whole loadable image
#   - .bss is NOLOAD and is zeroed by software/wolf3d/start.S
#
# Output: $HEX (default ./raycast_test.hex), one 32-bit little-endian word per
# line -- exactly what tb_bottleneck.sv's $readmemh expects.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM="$(cd "$HERE/.." && pwd)"                 # 27_CPU_GPU/sim
SW="$(cd "$SIM/../software" && pwd)"          # 27_CPU_GPU/software (gpu.h)
W3D="$SW/wolf3d"                              # raycast.c/h, start.S, link.ld
OUT="${OUT:-${TMPDIR:-/tmp}/bottleneck_build}"
HEX="${HEX:-$HERE/raycast_test.hex}"
FRAMES="${FRAMES:-3}"
OPT="${OPT:--O2}"

for tool in riscv64-elf-gcc riscv64-elf-as riscv64-elf-objcopy \
            riscv64-elf-objdump riscv64-elf-nm python3; do
    command -v "$tool" >/dev/null 2>&1 || { echo "ERROR: missing $tool" >&2; exit 1; }
done

mkdir -p "$OUT"

ARCH="-march=rv32im_zicsr -mabi=ilp32"
CFLAGS="$OPT -ffreestanding -fno-builtin -fno-pic -fno-pie -msmall-data-limit=0
        -fno-asynchronous-unwind-tables -fno-unwind-tables -DFRAMES=$FRAMES"

echo "=== 1/4: compile (rv32im_zicsr, $OPT, FRAMES=$FRAMES) ==="
# shellcheck disable=SC2086
riscv64-elf-gcc $ARCH $CFLAGS -Wall -Wextra -Wno-unused-parameter \
    -I"$SW" -I"$W3D" -S "$HERE/raycast_test.c" -o "$OUT/raycast_test.s"
# shellcheck disable=SC2086
riscv64-elf-gcc $ARCH $CFLAGS -Wall -Wextra -Wno-unused-parameter \
    -I"$SW" -I"$W3D" -S "$W3D/raycast.c" -o "$OUT/raycast.s"

echo "=== 2/4: assemble and link (entry 0x0008_0000) ==="
riscv64-elf-as $ARCH -o "$OUT/start.o" "$W3D/start.S"
riscv64-elf-as $ARCH -o "$OUT/raycast_test.o" "$OUT/raycast_test.s"
riscv64-elf-as $ARCH -o "$OUT/raycast.o" "$OUT/raycast.s"
riscv64-elf-gcc $ARCH -nostdlib -nostartfiles -fno-pic -fno-pie \
    -Wl,-T,"$W3D/link.ld" -Wl,--no-relax \
    -o "$OUT/raycast_test.elf" "$OUT/start.o" "$OUT/raycast_test.o" "$OUT/raycast.o"

entry="$(riscv64-elf-nm "$OUT/raycast_test.elf" | awk '$3 == "_start" { print $1 }')"
[[ -n "$entry" ]] || { echo "ERROR: _start is not defined" >&2; exit 1; }
(( 16#$entry == 0x80000 )) || { echo "ERROR: _start at 0x$entry, not 0x80000" >&2; exit 1; }
echo "    _start = 0x$entry"

undef="$(riscv64-elf-nm -u "$OUT/raycast_test.elf")"
if [[ -n "$undef" ]]; then
    echo "ERROR: unresolved symbols (no libgcc in this image):" >&2
    echo "$undef" >&2
    exit 1
fi
echo "    no undefined symbols"

n_m="$(riscv64-elf-objdump -d "$OUT/raycast_test.elf" |
       grep -cE '[[:space:]](mul|mulh|mulhsu|mulhu|div|divu|rem|remu)[[:space:]]' || true)"
echo "    $n_m hardware multiply/divide instructions in the image"

echo "=== 3/4: extract the loadable bytes ==="
riscv64-elf-objcopy -O binary --only-section=.text "$OUT/raycast_test.elf" "$OUT/raycast_test.bin"

echo "=== 4/4: emit \$readmemh words ==="
python3 - "$OUT" "$HEX" <<'PY'
import sys
from pathlib import Path

out, hexpath = Path(sys.argv[1]), Path(sys.argv[2])
data = (out / "raycast_test.bin").read_bytes()
if not data:
    sys.exit("ERROR: empty image")
data += b"\x00" * ((-len(data)) % 4)

MAX = 0x0007_8000
if len(data) > MAX:
    sys.exit(f"ERROR: image is {len(data)} bytes, the loader accepts {MAX}")

words = [f"{int.from_bytes(data[i:i + 4], 'little'):08x}"
         for i in range(0, len(data), 4)]
if words[0] == "00000000":
    sys.exit("ERROR: first word is zero (is _start first in .text?)")

hexpath.parent.mkdir(parents=True, exist_ok=True)
hexpath.write_text("\n".join(words) + "\n")

total = 0
for w in words:
    total = (total + int(w, 16)) & 0xFFFF_FFFF
print(f"    {hexpath}: {len(words)} words, {len(data)} bytes, checksum 0x{total:08X}")
print(f"    first word {words[0]}")
print(f"IMAGE_WORDS={len(words)}")
PY
echo "done: $HEX"
