# CLAUDE.md

## What this is

MATLAB code for **"Optimal Target Shape for LiDAR Pose Estimation"** (J.-K. Huang, W. Clark, J. W. Grizzle, IEEE RA-L 2022, arXiv:2109.01181; PDF bundled as `OptimalShape_WOSolver_RAL_Longer.pdf`). Given the optimal (asymmetric, convex quadrilateral) target shape, it estimates the target's pose and vertices from LiDAR edge points. The fit minimises point-to-line distances between edge points and the template's edges. Each iteration is solved globally as a rotation-constrained QCQP through its Lagrangian dual SDP (from `global_sim3_solver`, after Briales & Gonzalez-Jimenez CVPR'17).

## Layout

- `estimate_pose_of_optimal_target.m`: main script (Fig. 9, 13, 14 and the per-pose results behind Table I / Fig. 10). `opts.dataset = 0` is simulation, where `getAngleNTranslationList.m` gives the pose list: 1-20 face-on at 2-40 m, 21-40 at roll/pitch/yaw 20/30/30 deg; +100/+200/... add noise levels. `opts.dataset = 6..9` are experimental datasets on the authors' disk; they are not released.
- `gen_sim_table.m`, `gen_exp_table.m`: print and plot stored results (`paper_results/2021/simulation/*.mat|csv`, `data/exp_result-*.mat`). They do not run the solver.
- `findEdgePointsFromLiDARPoints.m`, `findLineAsCorrespondence.m`, `computeLineEquations.m`, `createOptimalShape.m`: edge points, point-to-line correspondences, template lines and target construction.
- `data/original_shape.mat`: the optimal shape (template vertices).
- External MATLAB packages (not submodules): `matlab_utils`, `global_sim3_solver` and `lidar_simulator` (UMich-BipedLab), plus CVX. The README also lists the Optimization, Phased Array, Statistics and Parallel Computing toolboxes.

## Build / run (Docker, GNU Octave, no MATLAB)

```bash
docker build -t osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo .
docker run --rm --cpus=3 osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo
# all 40 noise-free poses, results.csv kept in ./out
docker run --rm --cpus=3 -e GPE_TARGETS=1:40 -e GPE_OUT=/out -v "$PWD/out:/out" \
  osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo
```

The default run reproduces Table I (13 noise-free rows) and prints `[demo] RESULT: PASS|FAIL`. A row passes when it is within 0.02 m in RMSE and e_t and within 1 deg in e_r of Table I. The run also prints the deviation from the authors' bundled `results_noise_free.csv`. CPU only; each pose takes about 35 s, most of it in the Octave LiDAR simulation.

## Docker section

- `Dockerfile`: `gnuoctave/octave:9.4.0`. It clones the three UMich-BipedLab dependencies and SeDuMi at pinned commits and compiles SeDuMi's MEX files. `matlab_utils` is pinned to 74ff0a9 (2021-06), before this repo's last commit. It copies the repo's `.m`, `data/`, `paper_results/2021/` and `docker/octave/`, and runs as the non-root user `gpe`.
- `docker/octave/run_demo.m`: the demo (Table I comparison). `gpe_estimate_sim_pose.m` is the headless simulation branch of `estimate_pose_of_optimal_target.m`: same numerical steps, without plots, saving or `pause`. `gpe_setup_paths.m` sets the path; `gpe_parse_list.m` parses `GPE_TARGETS`.
- `docker/octave/patches/`: replacements that take precedence on the path.
  - `solve_dual_template.m`: the same dual SDP (max lam_g s.t. Q + P(lam) PSD) solved with SeDuMi directly instead of through CVX.
  - `solveRCQP.m`, `solveRCQPAndSignedCost.m`, `findLineAsCorrespondence.m`: avoid `repmat` and dot-method calls on classdef object arrays, which Octave lacks.
  - `simulateLiDAR.m`, `genLiDARNoiseModel.m`, `parseLiDARStruct.m`: avoid MATLAB string arrays and `string +` concatenation.
- `docker/octave/shims/`: minimal Octave versions of `string`, `contains`, `maxk`, `mink`, `normrnd`, `procrustes`, `matlab.mixin.Copyable`, `matlab.mixin.Heterogeneous`. There is also an abstract-free `Correspondence` base class, because Octave cannot parse abstract method signatures outside @-folders.
- Not covered: the experimental results (Table II; the LiDAR/mocap data are not released), and the noisy simulation levels, which use random noise without a fixed seed and so do not match the CSV point for point.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo osrr/umich-bipedlab__global_pose_estimation_for_optimal_shape:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
