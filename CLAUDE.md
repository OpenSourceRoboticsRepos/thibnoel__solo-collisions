# CLAUDE.md

## What this is

`solo-collisions` (Thibault Noel, LAAS-CNRS, 2020) computes self-collision distances for the
Solo12 quadruped cheaply enough to run on embedded hardware:

- **Leg-to-leg**: each upper/lower leg segment is approximated by a capsule; the distance between
  two capsules is the segment-segment distance minus the radii. The full chain
  `q (12 joints) -> Pinocchio forward kinematics -> relative frame placement -> segment-segment distance`
  is taped with CppAD on `CppAD::cg::CG<double>` scalars and emitted as plain C code by
  CppADCodeGen, compiled on the fly into `libCG<name>.so` (and the sources saved in
  `cppadcg_sources/`). The generated C was also ported to an ESP32 (`esp_project/`).
- **Shoulder (base vs upper leg)**: offline collision maps of the shoulder (x/y rotations) computed
  with FCL on meshes (`src/python/npy_data/*.npy`), then approximated (Fourier series, SVM) for an
  embeddable model (`src/python/collision_approx_*.py`, `src/autocollision-shoulders-*` - WIP,
  hard-coded `/home/tnoel/...` CSV paths).

## Layout

- `src/codegen_helper.hpp` - `generateCSourceCode()`, `generateCompileCLib()` (CppADCodeGen + gcc `-Ofast`).
- `src/relative-placement-codegen.hpp`, `src/segment-segment-distance-codegen.hpp` - building blocks.
- `src/end2end_legs_collision_check.hpp` - end-to-end tapes (pair, full leg pair, all legs) + FCL reference.
- `src/autocollision-capsules-code-generation.hpp` / `src/autocollision-fcl-check.hpp` - latest version:
  `Capsule<Scalar>` struct, `tapeADCapsulesDistanceCheck()` for N frame pairs, `getSoloFCLResult()` (8x8 FCL matrix).
- `src/separate_codegen_demo.cpp` (target `sep_cg_demo`), `src/end2end_codegen_demo.cpp`
  (target `end2end_cg_demo FRAME1 FRAME2`) - the only targets in `src/CMakeLists.txt`.
  `autocollision-codegen-solo.cpp` / `autocollision-shoulders-main.cpp` are not built upstream.
- `src/python/` - pinocchio/hppfcl Python scripts (gepetto-gui viewer, matplotlib), shoulder map data.
- `cmake/` - jrl-cmakemodules git submodule (empty in a plain clone).

## Build (native)

Needs Pinocchio 2.4 built with hpp-fcl, urdfdom and CppADCodeGen support (2020 API:
`boost::shared_ptr` geometries, `Frame::parent`), CppAD, CppADCodeGen, and example-robot-data
installed at `/opt/openrobots/share/example-robot-data` (URDF path is hard-coded).

```
git submodule update --init      # or clone jrl-cmakemodules into cmake/
cmake -S . -B build && make -C build
cd some_writable_dir && /path/to/build/src/sep_cg_demo
```

The README's `main_codegen` target no longer exists.

## Docker (replication)

- `Dockerfile` - Ubuntu 20.04; builds CppAD 20200000.3, CppADCodeGen v2.4.3, hpp-fcl v1.4.5,
  Pinocchio v2.4.5 (collision + codegen, no Python) into `/opt/openrobots`, copies
  example-robot-data v3.4.0 robots, fetches jrl-cmakemodules at the submodule commit, builds the
  repo and `docker/solo_autocollision_check.cpp`. Non-root user `solo`.
- `docker/run_demo.sh` (default CMD) - runs `sep_cg_demo`, `end2end_cg_demo FL_UPPER_LEG FR_UPPER_LEG`,
  then `solo_autocollision_check $N_CONFIGS` (24 leg-leg capsule pairs: generated C vs hpp-fcl on random
  configs), ending with `[demo] RESULT: PASS|FAIL`. Outputs go to `$DEMO_OUTPUT_DIR` or a `mktemp -d` dir.

```
docker build --progress=plain -t osrr/thibnoel__solo-collisions:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/thibnoel__solo-collisions:demo
```

CPU only. The Python scripts (viewer, plots) are not part of the demo.
