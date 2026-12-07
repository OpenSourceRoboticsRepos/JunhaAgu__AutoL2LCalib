# CLAUDE.md

## What this is
AutoL2LCalib (Kim, Kim, Han, Kim, ICRA 2021): LiDAR-to-LiDAR extrinsic calibration from
point clouds only, using an arbitrary planar board, with a per-channel range-offset
correction (del_rho) estimated jointly with the 6-DoF pose. Only the MATLAB version is in
the repo (`MATLAB_VERSION/`); the README's C++ version was never published.

## Layout / architecture
- `MATLAB_VERSION/mainscript.m` - the whole pipeline (script, hardcoded Windows dataset path,
  `dbstop error`, interactive figures). Steps:
  1. `loadData` + `pcreadCustom` - read `association.txt` and ASCII PCD (x y z intensity ring time).
  2. `generateLidarImages` - 16 x 1801 range/intensity/index images (0.2 deg azimuth).
  3. Board extraction per LiDAR and frame: `suppOutliersAndExtForeground` (difference to the
     reference frame `ref_seq=1`, morphological open with `strel/imerode/imdilate`),
     `ransacPlane`, `restoreChannel` (grow along each ring), `checkRansacPlane`,
     `fitPlaneReweight` (IRLS Huber plane fit), `checkRatioPts`.
  4. `solveKabsch` (rotation from plane normals), `initialOptimization` (6-DoF from plane
     parameters), `biDirecOptimization` (Gauss-Newton on bidirectional point-to-plane
     residuals over pose + 16+16 range offsets, Huber weights).
  5. `scr_visualization*.m` - figures only.
- `functions/functions_transform` - `se3Exp/se3Log/so3Exp` (expm/logm).

## Build / run (Docker, GNU Octave 6.4, CPU only)
    docker build --progress=plain -t osrr/junhaagu__autol2lcalib:demo .
    # data: https://larr.snu.ac.kr/junha/submission2021/datasets.zip (767 MB) unzipped to <data>
    docker run --rm --cpus=3 --name osrr_autol2l -v <data>:/data:ro -v $PWD/out:/out \
        osrr/junhaagu__autol2lcalib:demo
`<data>` is the folder holding `config_1 ... config_4, config_perpendicular, four_lidars`.

## Docker (replication)
- `Dockerfile` - ubuntu:22.04 + `octave`, `octave-image` (strel/imerode/imdilate), `gnuplot-nox`
  (headless figure export), python3. No MATLAB toolbox shims were needed.
- `docker/run_calib.m` - Octave driver: patches a copy of `mainscript.m` inside the image
  (dataset path/name/type, drops `clear all` and `dbstop error`, keeps the initial pose),
  runs the unmodified algorithm, writes `result.txt` (T_01, rpy, range offsets,
  point-to-plane RMS before/after) and PNG figures.
- `docker/run_one.sh <dir/> <name> <1cams2lidars|0cams2lidars> <out_dir>` - one calibration.
- `docker/run_demo.sh` (default CMD) - runs `DEMO_SETS` (default `config_1/cut config_1/chess
  config_1/long`) and the four_lidars pairs `DEMO_PAIRS` (default `01 12`, built as two-LiDAR
  views with symlinks + a generated association.txt, mode `0cams2lidars`), `DEMO_JOBS` (3) in
  parallel (1 core each), then `docker/summarize.py` prints pose / offsets / point-to-plane RMS,
  the board-consistency check per configuration, the 4-LiDAR loop closure (only if pairs
  01 12 23 30 were run) and `[demo] RESULT: PASS|FAIL`.
- four_lidars: pair 3-0 always crashes in upstream `initialOptimization`: the Kabsch rotation
  is close to 180 deg, `logm` in `se3Log` has no principal log (negative eigenvalues), the
  Gauss-Newton step diverges and LAPACK aborts (`ZGEBAL ... XERBLA`). Pair 2-3 crashed the same
  way in one run and converged in another (unseeded RANSAC); 0-1 and 1-2 always converge.
- Gotchas: Octave `regexprep` is dot-all by default (`.*` crosses lines); `run()` changes to
  the script's folder; `dbstop error` is invalid in Octave; parallel runs need their own
  patched copy (per-run `tempname` dir); the per-point loops are slow in Octave
  (single-threaded, ~11-17 min per calibration); RANSAC is unseeded, so results vary by
  ~1 mm / 0.01 deg between runs; run containers with `--user $(id -u):$(id -g)` so `/out`
  is not root-owned.
