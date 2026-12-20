# CLAUDE.md

This file gives guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Segregator (Yin et al., ICRA 2023, arXiv 2301.07425): global (initial-guess-free) registration of two
LiDAR scans using semantic labels. Semantic clusters (car, trunk) give all-to-all centroid
correspondences; buildings and vegetation give FPFH correspondences; outliers are pruned with a
TEASER-style maximum-clique search on a consistency graph (length-based TRIMs, or G-TRIM when
`solving_w_cov: true`, which also uses cluster covariances), then GNC-TLS rotation and adaptive-voting
translation. ROS 1 (Noetic/Melodic) catkin package, C++17, CPU only.

## Build

catkin package `segregator`; dependencies: PCL, OpenCV, Eigen3, Boost, glog headers, ROS (`roscpp`,
`pcl_ros`, `cv_bridge`, `eigen_conversions`). CMake fetches PMC (`jingnanshi/pmc`, master) and Spectra
(pinned commit) with ExternalProject at configure time, into the build directory.

```bash
catkin build segregator      # in a catkin workspace
```

## Run

`roslaunch segregator run_segregator.launch` loads `config/segregator_params.yaml` and starts
`segregator_example` + RViz. The example registers the hard-coded pair `materials/000000.bin` ->
`materials/000030.bin` (KITTI 00 velodyne scans with SemanticKITTI-format `.label` files), prints the
4x4 `solution is:` matrix and timing, then publishes clouds/markers forever (`while (ros::ok())`).
The README mentions frames 0 and 4413; `materials/` also holds 000020 and 004413.
`src_indx`/`tgt_indx` in the YAML are read but unused.

`materials/kitti{00,05,06,07,08}_{3to5,8to10,10to15}.txt` list the loop-closure pairs of Table II
(83,989 pairs; they need the full KITTI odometry + SemanticKITTI data, not included).

## Architecture

- `examples/segregator_example.cpp` - the only executable: load scans + labels, cluster per class
  (`clusterManager`, DCVC or DBSCAN), FPFH matching for building/vegetation, solve, optional DRS
  certification, publish.
- `include/cluster_manager.hpp` - semantic clustering, centroids/covariances, FPFH extraction.
- `src/semantic_teaser.cpp`, `include/semantic_teaser.hpp` - multi-class correspondence setup and
  solver (`solve_for_multiclass`, `solve_for_multiclass_with_cov` = G-TRIM).
- `src/registration.cc`, `graph.cc`, `certification.cc`, `include/teaser/` - TEASER++ code (GNC-TLS,
  max clique via PMC, DRS certifier).
- `config/segregator_params.yaml` - cluster parameters per class, noise bounds, `USE_CERT`,
  `solving_w_cov`, yaw perturbation (`inital_yaw_rate`, units of pi) and label deterioration rate.

Pitfalls found during the replication:
- With the shipped `USE_CERT: true` the car/trunk centroids are divided by the scan extent (~160 m)
  while `noise_level` stays 0.2 and the solution is never scaled back: on 0->30 the estimate was off
  by 26.6 m / 179.5 deg and the DRS certifier then ran for over 12 minutes. `USE_CERT: false` gives
  correct poses in about 0.5 s.
- In `solve_for_multiclass_with_cov` the example passes `src_bg_covariances` for both source and
  target background covariances (`segregator_example.cpp`, call of `solve_for_multiclass_with_cov`).
- `include/teaser/registration.h` includes `glog/logging.h` (needs `libgoogle-glog-dev`), not listed
  in the README.

## Docker (replication)

- `Dockerfile` - `ros:noetic-perception-focal`; switches the dead `snapshots.ros.org` apt source to
  `packages.ros.org`; adds glog/scipy; pins PMC to 16af470 (2022-10-02); patches the in-image copy of
  the example so scan names/folder come from ROS params (`/data_dir`, `/src_name`, `/tgt_name`;
  defaults = upstream) and `/keep_publishing:=false` makes it exit after the solution; downloads the
  KITTI 00 ground-truth poses (evo test data) and seq. 00 calibration (pinned commits) for evaluation.
  Runs as non-root user `segregator`.
- `docker/segregator_headless.launch` - one registration without RViz (args `data_dir`, `src_name`,
  `tgt_name`, `solving_w_cov`, `inital_yaw_rate`, `label_deter_rate`, `use_cert`).
- `docker/run_demo.bash` (default CMD) - 12 registrations on the bundled pairs, evaluated by
  `docker/eval_pose.py` against the KITTI pose (paper's success test: < 2 m and < 5 deg) and against an
  ICP-refined ground truth; prints `[demo] RESULT: PASS|FAIL`.
- `docker/entrypoint.sh` - sources ROS and the workspace.

```bash
docker build -t osrr/pamphlett__segregator:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 osrr/pamphlett__segregator:demo
```
