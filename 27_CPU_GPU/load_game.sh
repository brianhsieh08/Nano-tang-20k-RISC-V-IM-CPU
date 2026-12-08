#!/bin/bash
# Loads the FPGA design and the space renderer onto the Tang Nano 20K.
# Run inside WSL as root (run_game.ps1 does that), with the board attached.
# The design lives in the board's RAM, so this is needed after every power-up.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for d in /root/tools/oss-cad-suite/bin /home/*/tools/oss-cad-suite/bin; do PATH=$d:$PATH; done

# Build the renderer from main.cpp first, so an edit there (the wireframe
# switch, for example) is what actually ends up on the board.
echo "building the renderer..."
(cd "$HERE/software/space_renderer" && bash build.sh > /tmp/load_game_build.log 2>&1) \
    || { tail -30 /tmp/load_game_build.log; echo "the renderer did not build: nothing was loaded"; exit 1; }

echo "loading the FPGA design..."
openFPGALoader -b tangnano20k "$HERE/build/cpu_gpu.fs" > /tmp/load_game_fpga.log 2>&1 \
    || { cat /tmp/load_game_fpga.log; exit 1; }
sleep 1

echo "sending the renderer..."
/usr/bin/python3 "$HERE/tools/send_program.py" "$HERE/software/space_renderer/space_renderer.hex" \
    -p /dev/ttyUSB1 --listen 2
