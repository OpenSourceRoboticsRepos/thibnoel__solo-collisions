---
venue: ICRA
year: 2021
repo: thibnoel__solo-collisions
url: https://github.com/thibnoel/solo-collisions
commit: 87bf492
paper: "-"
languages: C++, C, Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/solo_autocollision_check.cpp
base_image: ubuntu:20.04
gpu_required: "no"
data: bundled (Solo12 URDF/meshes from example-robot-data v3.4.0, fetched at build)
demo: generates and compiles C code (CppADCodeGen) for Solo12 leg-to-leg capsule distances and checks it against hpp-fcl on random joint configurations
run_command: docker build --progress=plain -t osrr/thibnoel__solo-collisions:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/thibnoel__solo-collisions:demo
result: partial
result_detail: "sep_cg_demo and end2end_cg_demo run (6 libCG*.so generated); 24-pair generated code vs FCL on 200 (and 2000) random configs: max error 4.4e-16 m, 0 collision-status disagreements, 1.3 us vs 62 us per evaluation; RESULT: PASS"
fixes: built 2020 stack from source (CppAD 20200000.3, CppADCodeGen v2.4.3 with test dir disabled, hpp-fcl v1.4.5, Pinocchio v2.4.5); git:// submodule URLs rewritten to https; empty jrl-cmakemodules submodule cloned at pinned commit; ROS_PACKAGE_PATH set so package://example-robot-data meshes resolve; added FCL comparison program for the latest (unbuilt upstream) capsule code
image_size: 2.51 GB
build_minutes: 7
work_minutes: 45
date: "2026-12-14"
---

## Summary

`solo-collisions` (LAAS-CNRS, 2020) generates fast C code for self-collision distances of the Solo12 quadruped: leg segments are approximated by capsules and the whole chain joint angles -> Pinocchio forward kinematics -> segment-segment distance is taped with CppAD and emitted/compiled with CppADCodeGen. In Docker (Ubuntu 20.04, 2020-era Pinocchio/hpp-fcl built from source, CPU only) both upstream demo targets build and run, and an added check program shows the generated code for all 24 leg-leg capsule pairs matches hpp-fcl to machine precision while being ~45x faster. The paper could not be identified (README names none; a web search found no match), so no paper numbers were compared.

## Repository

- C++ header-only code in `src/` (CppADCodeGen helpers, relative placement, segment-segment distance, end-to-end tapes, FCL reference), two CMake targets: `sep_cg_demo`, `end2end_cg_demo`. Newer `autocollision-codegen-solo.cpp` and `autocollision-shoulders-main.cpp` are not in CMake.
- `src/python/`: shoulder collision maps (bundled `.npy`), Fourier/SVM approximations, gepetto-gui scripts.
- `esp_project/`: ESP32 port of the generated C code (needs hardware).
- `cmake/` is a jrl-cmakemodules submodule (gitlab.laas.fr URL), empty in the checkout.
- Hard-coded URDF path `/opt/openrobots/share/example-robot-data/robots/solo_description/robots/solo12.urdf`.
- Last commit 2020-06-19 ("Shoulder collision code generation (WIP)").

## Steps

1. Read README/sources. API is Pinocchio 2.4/hpp-fcl 1.x (`boost::shared_ptr<fcl::CollisionGeometry>`, `Frame::parent`), so Pinocchio 3 / hpp-fcl 2+ from robotpkg would not compile. Chose to build the June-2020 stack from source into `/opt/openrobots` on Ubuntu 20.04: CppAD 20200000.3, CppADCodeGen v2.4.3, hpp-fcl v1.4.5, Pinocchio v2.4.5 (collision + codegen + urdfdom, no Python), example-robot-data v3.4.0 robots copied. All builds with `make -j3`; containers run with `--cpus=3`.
2. Build 1: CppADCodeGen configure failed: `CMake Error at test/CMakeLists.txt:54: GoogleTest source folder not found` -> `sed` removes `ADD_SUBDIRECTORY(test ...)` in the dependency clone.
3. Build 2: hpp-fcl submodules use `git://github.com/...` (`errno=Connection timed out`, retries) -> stopped build, added `git config --global url."https://github.com/".insteadOf git://github.com/`.
4. Build 3 succeeded (~7 min). The repo's empty `cmake/` submodule is filled in the image by cloning jrl-cmakemodules (GitHub mirror) at the pinned commit 44bb9d8. `docker/solo_autocollision_check.cpp` (compiled with g++ in the image) uses the upstream `tapeADCapsulesDistanceCheck`/`getSoloFCLResult` for the 24 pairs with the capsule sizes of `autocollision-codegen-solo.cpp`.
5. Run 1: `sep_cg_demo` OK; `end2end_cg_demo` aborted: `Mesh package://example-robot-data/robots/solo_description/meshes/stl/solo12/solo_12_base.stl could not be found` (the hard-coded package dir does not match the package:// scheme) -> `ENV ROS_PACKAGE_PATH=/opt/openrobots/share`.
6. Run 2: all three steps run, `RESULT: PASS`. Also ran 2000 configs: PASS. Final image runs as non-root user `solo`; outputs go to a `mktemp -d` dir (or `$DEMO_OUTPUT_DIR`).

## Result

```
[demo] === 1/3 sep_cg_demo (relative placement + segment-segment distance codegen) ===
[demo] generated C code: 251 lines; evaluation:
Time taken by function (FK) : 10.173 microseconds
Time taken by function (Pinocchio FK) : 55.039 microseconds
Time taken by function (SSD) : 0.463 microseconds
[demo] === 2/3 end2end_cg_demo FL_UPPER_LEG FR_UPPER_LEG (all-legs codegen vs FCL) ===
Time taken by function: 6.848 microseconds
	Dist. result (FCL): 0.12853
Max error from 100 random config. evaluations : 0.503662
[demo] === 3/3 solo_autocollision_check (200 random configs, 24 pairs, codegen vs FCL) ===
[demo] codegen + gcc compile of libCGsolo_autocollision.so: 755 ms
[demo] config 0, first 4 pairs (FL-FR): codegen =  0.119787  0.140149 0.0906262 0.0584233 | FCL = 0.119787 0.140149 0.0906262 0.0584233
[demo] configs with >=1 leg-leg collision (codegen): 27
[demo] colliding pairs: codegen 31, FCL 31, status disagreements 0
[demo] max |codegen - FCL| on separated pairs (4769): 4.44089e-16 m
[demo] mean eval time: codegen (24 pairs) 1.32083 us, pinocchio+FCL 62.6102 us
[demo] RESULT: PASS
```
2000 configs: 360/360 colliding pairs agree, max error 4.4e-16 m, 1.34 us vs 61.5 us.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/thibnoel__solo-collisions.git
cd thibnoel__solo-collisions
docker build --progress=plain -t osrr/thibnoel__solo-collisions:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/thibnoel__solo-collisions:demo
# more configurations / keep outputs:
docker run --rm -e N_CONFIGS=2000 -e DEMO_OUTPUT_DIR=/home/solo/out osrr/thibnoel__solo-collisions:demo
```

## Limitations / notes

- Paper not identified (no citation in the repo, web search inconclusive); `paper: -`.
- The upstream `end2end_cg_demo` reports a large "Dist. error"/"Max error" (0.13-0.53 m): it compares the FCL distance of the requested pair with `Y_test[0]` of the all-legs output, which is a zero diagonal-block entry of the 8x8 matrix (an indexing issue in that WIP demo, not a build problem); its printed 8x8 codegen matrix is plausible. The newer capsule code checked by `solo_autocollision_check` agrees with FCL to 4e-16 m.
- Not run: shoulder collision part (Python Fourier/SVM approximation, WIP C++ with hard-coded `/home/tnoel/...` CSV paths), gepetto-gui visualisation scripts, ESP32 firmware (`esp_project/`, needs hardware).
- CPU only; no GPU path needed. Timings are on a 3-CPU-limited container and vary run to run.

## Reviewer note (main session, 2026-12-14)

Downgraded from success to partial. The leg-leg capsule code generation runs and matches FCL exactly. But the paper could not be identified, so no number from it was compared. The shoulder self-collision part was not run either: its Python Fourier/SVM approximation and the C++ that hard-codes /home/tnoel paths. That part may be the paper's main contribution.
