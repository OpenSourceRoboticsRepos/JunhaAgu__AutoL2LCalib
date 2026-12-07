---
venue: ICRA
year: 2021
repo: JunhaAgu__AutoL2LCalib
url: https://github.com/JunhaAgu/AutoL2LCalib
commit: bc41911
paper: Automated Extrinsic Calibration for 3D LiDARs with Range Offset Correction using an Arbitrary Planar Board
languages: MATLAB (run in GNU Octave 6.4)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_calib.m, docker/run_one.sh, docker/run_demo.sh, docker/summarize.py
base_image: ubuntu:22.04
gpu_required: "no"
data: downloaded authors' datasets.zip (804 MB zip, 3.2 GB unzipped, public, no login); demo uses config_1 chess/cut/long and four_lidars/calibration
demo: runs the unmodified MATLAB pipeline (board extraction, Kabsch, initial + bidirectional pose/range-offset optimisation) headless in Octave on config_1 with 3 boards and four_lidars pairs 0-1, 1-2; reports T_01, per-channel range offsets, point-to-plane RMS, board consistency
run_command: docker build --progress=plain -t osrr/junhaagu__autol2lcalib:demo . && docker run --rm --cpus=3 --user $(id -u):$(id -g) --name osrr_autol2l -v <data>:/data:ro -v $PWD/out:/out osrr/junhaagu__autol2lcalib:demo
result: partial
result_detail: "config_1 cut/chess/long: 51/52, 51/52, 49/51 valid poses, t_01 ~ (0.006-0.018, -0.400, -0.001..-0.010) m, boards agree within 0.26 deg / 13.9 mm, range offsets up to ~16 mm, p2p RMS 8.1-9.3 -> 7.3-7.7 mm; four_lidars pairs 0-1, 1-2, 2-3 calibrated (2-3: roll -89.9 deg, sideways LiDAR 3) but 3-0 crashes in upstream se3Log/logm (2 of 2 runs), so no 4-LiDAR loop closure; dataset has no reference extrinsics, paper tables not accessible; default demo RESULT: PASS"
fixes: ran MATLAB code in Octave + octave-image (strel/imerode/imdilate), no toolbox shims needed; driver patches a temporary copy of mainscript.m (Windows dataset path, dbstop error, clear all), absolute addpath because run() changes directory; per-run temp dir for parallel runs; fonts-freefont-otf + ghostscript + gnuplot for headless PNG export; four_lidars pairs built as two-LiDAR views (symlinks + generated association.txt, mode 0cams2lidars)
image_size: 715 MB
build_minutes: ~7
work_minutes: ~110
date: "2026-12-07"
---

## Summary

AutoL2LCalib estimates the extrinsic pose between two 3D LiDARs from point clouds of a hand-held
planar board of any shape. It estimates a per-channel range offset for each LiDAR jointly with the
pose. The repository contains only the MATLAB version (24 `.m` files). The README's C++/ROS
version was never published. Without a MATLAB licence, the code runs unmodified in GNU Octave 6.4
(Ubuntu 22.04) plus the `octave-image` package. No toolbox shims were needed.

A small Octave driver (`docker/run_calib.m`) patches a temporary copy of `mainscript.m`: the
dataset path and name, and the removal of `dbstop error` and `clear all`. It then runs the
pipeline headless and writes the pose, range offsets, point-to-plane residuals and the
figures as PNG files. The demo calibrates `config_1` with all three boards
(chess, cut, long) and the `four_lidars` pairs 0-1 and 1-2.

- **What works:** all five calibrations converge to plausible, mutually consistent extrinsics.
  The three boards agree within 0.26 deg / 13.9 mm. The range-offset refinement lowers the
  point-to-plane RMS.
- **What fails:** the `four_lidars` pair 3-0 crashes in the upstream code in both runs.
  `se3Log`/`logm` in `initialOptimization` fails for a relative rotation near 180 deg. Pair 2-3
  crashed in one run and converged in the other. So the 4-LiDAR loop closure could not be
  evaluated.
- **No reference values:** despite the README, the dataset ships no reference extrinsics (only
  `.pcd`, `.png` and `association.txt`). The paper's tables could not be accessed (IEEE
  paywall, no preprint found). The comparison is therefore limited to internal consistency.
  Hence `partial`.

## Repository

- `MATLAB_VERSION/mainscript.m`: the whole pipeline as a script, with a hardcoded Windows path
  `D:\lidar_plane_data\datasets\config_1\`, `dbstop error` and interactive figures.
- `functions/functions_dataload`: association file and ASCII PCD reader.
- `functions/functions_algorithm`:
  - range-image generation
  - background subtraction against frame 1 (`ref_seq`), with a morphological open
  - RANSAC, ring-wise region growing ("restoration") and an IRLS/Huber plane fit
  - Kabsch rotation from plane normals
  - initial 6-DoF optimisation on plane parameters
  - bidirectional point-to-plane Gauss-Newton over the pose plus 16+16 range offsets
- `functions/functions_transform`: `se3Exp/se3Log` via `expm/logm`.
- Dataset (`datasets.zip`, public): `config_1..4` (two VLP-16, boards chess/cut/long, 48-52
  poses each), `config_perpendicular` (chess) and `four_lidars` (4 VLP-16, 38 calibration
  poses). LiDAR 3 is mounted sideways (see `imgs/aligned_four_lidars.png`).

## Steps

1. Read the code. It is plain MATLAB. The only toolbox functions are `strel`, `imerode` and
   `imdilate` (Image Processing), all in Octave's `octave-image`. Built a `Dockerfile` on
   `ubuntu:22.04` with `octave`, `octave-image`, `gnuplot-nox` and `python3`.
2. Download: the first `curl` got "Connection reset by peer". A resumed `curl -C - --retry`
   finished in about 18 min (804,449,176 bytes). The README says "All extrinsic relative poses
   ... are included in each folder", but `find` shows only pcd/png/association.txt files.
3. Driver problems, in order:
   - `mainscript.m` starts with `dbstop error`. Octave rejects it
     (`add_breakpoint: unable to find function 'error'`), so the driver comments it out.
   - Octave's `regexprep` is dot-all by default. `^dir_to_dataset\s*=.*$` swallowed the rest
     of the script, so the run silently did nothing. Fixed with `[^\n]*`.
   - `run()` changes into the script's directory, which broke the relative `addpath`s. The
     driver now uses absolute paths and also adds `MATLAB_VERSION` to the path for
     `scr_visualization*.m`.
   - Headless figures failed with `ft_text_renderer: invalid bounding box` (no fonts) and then
     with `'gs' binary is required`. Added `fonts-freefont-otf` and `ghostscript` and used the
     gnuplot toolkit with invisible figures.
   - Output files were root-owned. Containers now run with `--user $(id -u):$(id -g)` and
     `HOME=/tmp`.
4. First complete run, config_1/cut, single process: 51/52 valid poses (frame 1 is the
   background reference). Gauss-Newton converged in 9 iterations. 780 s on 1 core, host load
   about 13-21 on 16 cores. The aligned-cloud figure shows LiDAR0/LiDAR1 overlapping.
5. Full demo with 3 calibrations in parallel. chess, cut and long gave nearly identical
   results, and `long` reported `n_data: 52`, although it has 51 poses. Cause: all three
   Octave processes wrote the same `/tmp/mainscript_octave.m` and overwrote each other's
   dataset name. Fixed with a per-run `tempname` directory and reran.
6. Rerun: all three boards plus `four_lidars` pairs 0-1 and 1-2 converge. Pairs 2-3 and 3-0
   crash:
   ```
   warning: logm: principal matrix logarithm is not defined for matrices with negative eigenvalues
       se3Log at line 2 / initialOptimization at line 7
   ZGEBAL: parameter number 3 is invalid
   error: Fortran procedure terminated by call to XERBLA
   ```
   Suspected a reflection from `solveKabsch`, which returns `V*U'` without a det correction.
   Tested a det-corrected copy on pairs 2-3 and 3-0. det(V*U') was +1 in both, so the
   hypothesis was wrong and the shim was removed again.

   In that run, pair 2-3 converged in 16 iterations (unseeded RANSAC gives different board
   extractions). Pair 3-0 failed again in the same place. The Kabsch rotation for 3-0 is near
   180 deg, where `logm` has no principal logarithm. This is an upstream numerical limitation
   of `se3Log` via `logm`. MATLAB's `logm` was not available to check whether it behaves
   differently.
7. Set the default `DEMO_PAIRS` to `01 12`, the pairs that work reliably. `summarize.py` on
   those outputs gives `RESULT: PASS`. The full timed run was the `01 12 23 30` run in step 6;
   the default pair list is a subset of it.

## Result

Full run on 3 cores (`--cpus=3`, 3 Octave processes of 1 core each): 7 calibrations in 1544 s
wall time. Host load average went from 9.3 to 8.1-10.9 (16 cores, busy). Single calibrations
took 660-1000 s. The summary, restricted to the default set:

```
[demo] config_1_chess: valid 51/52  t[m] +0.0183 -0.4001 -0.0008  rpy[deg] +0.355 +0.068 +0.493
[demo]   p2p RMS [mm]: init 9.29 -> final pose 15.52 -> +range offsets 7.72  (1000 s) ok
[demo] config_1_cut: valid 51/52  t[m] +0.0063 -0.3997 -0.0079  rpy[deg] +0.536 -0.059 +0.549
[demo]   p2p RMS [mm]: init 8.07 -> final pose 8.41 -> +range offsets 7.69  (680 s) ok
[demo]   del_rho0 [mm]: +9.3 +8.5 -2.4 -2.1 +9.6 -2.2 +4.7 -1.3 +0.3 +1.1 +10.2 +1.3 +8.5 +10.9 +1.9 +12.7
[demo]   del_rho1 [mm]: -13.6 +2.3 +3.6 +2.5 -3.2 -5.2 +3.1 -4.8 -4.5 -3.7 -6.1 +1.7 -7.6 -8.6 -6.7 -9.3
[demo] config_1_long: valid 49/51  t[m] +0.0082 -0.3985 -0.0098  rpy[deg] +0.496 -0.148 +0.484
[demo]   p2p RMS [mm]: init 8.25 -> final pose 9.34 -> +range offsets 7.34  (790 s) ok
[demo] four_lidars_pair01: valid 36/38  t[m] -0.0003 -0.3981 -0.0052  rpy[deg] -0.411 -0.409 -44.520
[demo]   p2p RMS [mm]: init 8.51 -> final pose 9.23 -> +range offsets 7.34  (854 s) ok
[demo] four_lidars_pair12: valid 36/38  t[m] +1.8423 -0.8750 +1.2489  rpy[deg] -18.363 +8.569 +74.232
[demo]   p2p RMS [mm]: init 8.90 -> final pose 9.48 -> +range offsets 7.35  (662 s) ok
[demo] config_1: max difference between boards chess, cut, long: rotation 0.260 deg, translation 13.9 mm ok
[demo] RESULT: PASS
```

Extra run with pairs 2-3 and 3-0 (523 s wall time, host load about 7-10.6):

```
[demo] four_lidars_pair23: valid 37/38  t[m] +0.0052 +0.1449 -0.4763  rpy[deg] -89.930 -1.508 +1.594
[demo]   p2p RMS [mm]: init 11.24 -> final pose 14.74 -> +range offsets 7.46  (520 s) ok
[demo] four_lidars_pair30: NO RESULT (crash in initialOptimization: se3Log/logm, LAPACK XERBLA)
```

How to read these numbers:

- `T_01` maps LiDAR-1 points into the LiDAR-0 frame.
- RMS "init" is the initial pose (normal/plane-parameter optimisation) without offsets, measured
  against planes fitted to the raw points.
- "final pose" is the final pose without offsets, measured against the same raw-point planes.
- "+range offsets" is the final pose plus offsets, measured against the refitted planes, which
  is the paper's model.

Run-to-run repeatability (unseeded RANSAC): config_1/cut over 3 runs gave t_01 within 0.7 mm and
rpy within 0.01 deg. Range offsets varied by a few mm, and the final RMS was 6.84-7.69 mm.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/JunhaAgu__AutoL2LCalib.git
cd JunhaAgu__AutoL2LCalib
curl -L -C - --retry 5 -o datasets.zip https://larr.snu.ac.kr/junha/submission2021/datasets.zip
mkdir -p <data> && unzip -q datasets.zip -d <data>     # <data>/config_1 ... <data>/four_lidars
docker build --progress=plain -t osrr/junhaagu__autol2lcalib:demo .
mkdir -p out
docker run --rm --cpus=3 --user $(id -u):$(id -g) --name osrr_autol2l \
  -v <data>:/data:ro -v $PWD/out:/out osrr/junhaagu__autol2lcalib:demo
# other sets / pairs (e.g. all configs, or all four_lidars pairs incl. the failing 3-0):
docker run --rm --cpus=3 --user $(id -u):$(id -g) -e "DEMO_SETS=config_2/cut config_3/cut" \
  -e "DEMO_PAIRS=01 12 23 30" -v <data>:/data:ro -v $PWD/out:/out osrr/junhaagu__autol2lcalib:demo
```

The run takes about 25 min on 3 cores. Each calibration writes `out/<name>/result.txt`,
`T_01.txt`, `octave.log` and `fig_*.png` (the original MATLAB figures: board extraction, the
optimisation traces, aligned clouds).

## Limitations / notes

- **No ground truth.** The dataset contains no reference extrinsics, although the README says it
  does. The ICRA paper's tables could not be read (IEEE Xplore paywall, no preprint found). The
  check is internal consistency instead:
  - the same rig calibrated with three different boards agrees within 0.26 deg / 13.9 mm
  - the 0.40 m baseline is plausible for the photographed rig
  - pair 2-3 recovers the -90 deg roll of the sideways LiDAR 3

  Whether this matches the paper's reported accuracy is not verified.
- **No loop closure.** `four_lidars` pair 3-0 always fails in upstream `initialOptimization`
  (`se3Log` via `logm` near a 180 deg rotation; Octave 6.4 aborts in LAPACK). Pair 2-3 is
  intermittent. So the 4-LiDAR loop closure `T01*T12*T23*T30` could not be computed.
  `summarize.py` supports it if all four pairs succeed. MATLAB's `logm` may behave
  differently; this could not be checked.
- **Not deterministic.** RANSAC is unseeded (`rand` without a seed), so results vary slightly
  between runs.
- **Slow in Octave.** The per-point loops take 11-17 min per calibration on one core, about
  3 min of which is ASCII PCD loading. Each Octave process is single-threaded, so the demo runs
  3 calibrations in parallel under `--cpus=3`.
- **Residual reporting.** The paper's mainscript prints only the Gauss-Newton step norms. The
  RMS values are computed by the driver from the algorithm's own outputs (`data.l0/l1`).
- **Upstream files untouched.** The `mainscript.m` changes live only in a temporary copy
  inside the container. The figures are rendered with gnuplot, headless.
- **CPU only, no GPU needed.**
