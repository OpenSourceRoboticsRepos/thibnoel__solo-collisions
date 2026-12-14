#!/bin/bash
# Headless demo for solo-collisions: runs the two upstream code-generation demos
# and the codegen-vs-FCL check, in a scratch directory (the demos write the
# generated libCG*.so and cppadcg_sources/ into the current directory).
set -euo pipefail

BUILD_DIR=${SOLO_BUILD_DIR:-/opt/solo-collisions/build}
WORK_DIR=${DEMO_OUTPUT_DIR:-$(mktemp -d)}
N_CONFIGS=${N_CONFIGS:-200}
mkdir -p "$WORK_DIR"
cd "$WORK_DIR"
echo "[demo] output directory: $WORK_DIR"

echo "[demo] === 1/3 sep_cg_demo (relative placement + segment-segment distance codegen) ==="
"$BUILD_DIR/src/sep_cg_demo" > sep_cg_demo.log
echo "[demo] generated C code: $(wc -l < sep_cg_demo.log) lines; evaluation:"
sed -n '/---- CODE EVALUATION ----/,$p' sep_cg_demo.log | grep -E "Time taken|----"

echo "[demo] === 2/3 end2end_cg_demo FL_UPPER_LEG FR_UPPER_LEG (all-legs codegen vs FCL) ==="
"$BUILD_DIR/src/end2end_cg_demo" FL_UPPER_LEG FR_UPPER_LEG | grep -E "Dist\.|Time taken|error"

echo "[demo] === 3/3 solo_autocollision_check ($N_CONFIGS random configs, 24 pairs, codegen vs FCL) ==="
"$BUILD_DIR/solo_autocollision_check" "$N_CONFIGS"
ls -1 "$WORK_DIR"/*.so
