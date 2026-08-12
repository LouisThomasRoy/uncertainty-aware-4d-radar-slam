# Uncertainty-Aware Scan Accumulation and Localizability-Weighted Pose Graph for Multi-Radar 4D Radar SLAM

> **Note on anonymity.** This repository accompanies a manuscript currently under double-blind
> review (IEEE Robotics and Automation Letters). Author and institutional identity have been
> withheld from the code, configuration files, and this README in accordance with the review
> process. Please do not attempt to de-anonymize the authors. A full citation and links to the
> released dataset will be added once the review process concludes.

## Overview

Automotive-grade 4D FMCW radar is inexpensive, weather-robust, and returns only a few hundred
points per scan, which makes single-scan registration unreliable. This repository implements a
4D radar SLAM system built around two ideas:

1. **Uncertainty-aware scan accumulation** — every point accumulated into a scan-matching cloud
   carries a covariance formed from the radar sensor model *and* from the trajectory covariance
   of a radar-inertial EKF, compounded over the accumulation window by an adjoint recursion. The
   construction extends to any number of radars of differing orientation contributing to one
   cloud.
2. **Localizability-weighted scan-matching covariance** — a per-scan localizability Hessian,
   built from point surface normals, anisotropically scales the information matrix of each
   scan-matching pose-graph edge, so that geometric degeneracy is expressed as a covariance the
   global optimization can trade off against every other constraint, without a hand-chosen
   degeneracy threshold.

The system is evaluated on the public HeRCULES and SNAIL Radar benchmarks and on the *Outdoors*
dataset (multi-radar recordings released alongside this work — see below).

## Pipeline

<p align="center">
  <img src="doc/pipeline.png" alt="System pipeline" width="640"/>
</p>

Raw radar and IMU feed a Doppler-inertial EKF **(a)**, whose relative pose and covariance drive
uncertainty-aware accumulation **(b)**. The accumulated cloud, carrying a per-point covariance, is
registered scan-to-scan **(c)**, where a localizability Hessian anisotropically weights the
resulting edge. Scan-matching edges, Doppler-inertial edges, and Scan-Context loop closures **(e)**
are optimized in a g2o pose graph **(d)**.

The per-point covariance that distinguishes this accumulation is illustrated below: (a) a uniform
covariance, (b) the radar sensor noise model alone, and (c) the proposed model, which compounds the
sensor term with the EKF trajectory covariance over the accumulation window.

<p align="center">
  <img src="doc/accumulation_covariance.png" alt="Per-point covariance over an accumulated cloud" width="620"/>
</p>

## Repository layout

| Path | Description |
|---|---|
| `src/rio/x_rio` | Radar-inertial EKF (Doppler ego-velocity + IMU), online extrinsic calibration. Fork of [x_rio](https://github.com/christopherdoer/rio), modified. |
| `src/rio/rio_utils`, `src/rio/reve` | Supporting radar ego-velocity / utility libraries from the same upstream project. |
| `src/rio/rpg_trajectory_evaluation` | Trajectory evaluation utilities (unmodified upstream). |
| `src/radar_accumulator` | Uncertainty-aware temporal/multi-radar point accumulation (this work's core contribution — Section on accumulation in the paper). |
| `src/4DRadarSLAM` (package `radar_graph_slam`) | Pose-graph back end: scan-to-scan registration, localizability-weighted edge covariance, Scan-Context loop closure, g2o optimization. Fork of [4DRadarSLAM](https://github.com/zhuge2333/4DRadarSLAM), modified. Also contains the pipeline launch files (see below). |
| `src/ndt_omp` | Fast NDT/GICP registration primitives (unmodified upstream). |
| `src/fast_apdgicp` | Adaptive-probability-distribution GICP variant (unmodified upstream). |
| `src/barometer_bmp388` | Barometer message definitions, used only if `enable_barometer:=true` (disabled by default). |
| `src/catkin_simple` | Build-system helper (unmodified upstream). |
| `docker/` | ROS Noetic build environment (`Dockerfile`, `entrypoint.sh`) — the authoritative dependency list. |

## Getting started

The whole path from an empty machine to a running pipeline. Everything below assumes Docker; if
you already run Ubuntu 20.04 with ROS Noetic natively, skip to [step 3](#3-build-the-workspace)
and use the native dependency list instead.

### 1. Clone the repository

```bash
git clone https://anonymous.4open.science/r/uncertainty-aware-4d-radar-slam-58DD/ catkin_ws
cd catkin_ws
```

### 2. Build and start the container

The image carries ROS Noetic and every build dependency (`libg2o`, GTSAM, PCL, Eigen, `yaml-cpp`,
tcmalloc). The workspace is bind-mounted rather than copied in, so edits on the host take effect
immediately without rebuilding the image.

```bash
docker build -t radar-slam docker/
```

The pipeline launch files open RViz by default, so the container needs access to your X server:

```bash
xhost +local:docker            # once per login session

docker run -it --rm \
    --name radar-slam \
    --net=host \
    --env DISPLAY=$DISPLAY \
    --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --volume "$(pwd)":/catkin_ws \
    --volume /path/to/datasets:/data:ro \
    radar-slam
```

Replace `/path/to/datasets` with wherever you unpacked the sequences (see step 4); it appears
inside the container as `/data`. To run without a display, drop the three X-related options and
pass `enable_rviz:=false` when launching.

### 3. Build the workspace

Inside the container (or natively):

```bash
cd /catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin build
source devel/setup.bash
```

On memory-constrained machines build with reduced parallelism — `catkin build -j2 -p1`. The
registration and pose-graph translation units are heavy enough that a fully parallel build can
exhaust available RAM and get the compiler killed.

Native builds need Ubuntu 20.04 + ROS Noetic with `python3-catkin-tools`, `ros-noetic-libg2o`,
`ros-noetic-gtsam`, `ros-noetic-geodesy`, `ros-noetic-nmea-msgs`, `libyaml-cpp-dev`,
`libgoogle-perftools4`, `gfortran`, PCL and Eigen3; `docker/Dockerfile` is the authoritative list.

`gfortran` is easy to miss: `radar_ego_velocity_estimator` compiles the bundled ODRPACK sources
(`src/odrpack/*.f`) and calls `enable_language(Fortran)`. That dependency is not declared in the
package's `package.xml`, so `rosdep install` will not pull it in, and without it CMake fails with
`No CMAKE_Fortran_COMPILER could be found` before any C++ is compiled.

Two further notes for native builds, both handled inside the container already:

- If you install GTSAM from the `ros-noetic-gtsam` Debian package, its shared objects land in
  `/opt/ros/noetic/lib/x86_64-linux-gnu`, which is not on the static linker's default search
  path, and `radar_graph_slam` fails to link with `cannot find -lgtsam_unstable`. Export
  `LIBRARY_PATH=/opt/ros/noetic/lib/x86_64-linux-gnu` before `catkin build`. (Runtime is fine —
  ROS `setup.bash` already puts that directory on `LD_LIBRARY_PATH`.) Building GTSAM from source
  into `/usr/local` avoids this instead.
- `rosdep install` prints `Cannot locate rosdep definition for [python-serial]` for
  `barometer_bmp388`. This is harmless — the key is the ROS 1 / Python 2 era spelling of
  `python3-serial`, and the package is disabled by default (`enable_barometer:=false`). The `-r`
  flag in the command above tells rosdep to continue past it.

### 4. Get a dataset

No rosbags are distributed in this repository. The multi-radar **Outdoors** dataset released with
this work is on Zenodo: [10.5281/zenodo.21894059](https://doi.org/10.5281/zenodo.21894059).
Download and unpack a sequence so that it looks like:

```
/path/to/datasets/Outdoors_Release/ditches/
├── data_ros1_radaronly.bag
├── radar0_config.yaml
├── radar1_config.yaml
├── radar2_config.yaml
└── ground_truth.tum
```

The HeRCULES and SNAIL Radar benchmarks are obtained from their own publications and carry a
single forward-facing radar; their sequences follow the same per-sequence layout, with only
`radar0_config.yaml`.

### 5. Run the pipeline

```bash
roslaunch radar_graph_slam radar_online_rover.launch \
    data_path:=/data/Outdoors_Release/ditches/
```

The trailing slash on `data_path` matters — it is concatenated directly with the bag and
calibration filenames. RViz opens with the accumulated cloud, the estimated trajectory and the
ground-truth path; the optimized trajectory is recorded to `<data_path>/result.bag` unless you
pass `record:=false`.

## The three pipeline configurations

One launch file per dataset family, differing in radar count and per-sequence tuning. Each takes
the same `data_path` argument:

```bash
# SNAIL Radar sequences
roslaunch radar_graph_slam radar_online_snail.launch data_path:=/path/to/SNAIL/20240123_3/

# HeRCULES sequences
roslaunch radar_graph_slam radar_online_hercules.launch data_path:=/path/to/HeRCULES/Bridge01/

# Outdoors dataset (multi-radar)
roslaunch radar_graph_slam radar_online_rover.launch data_path:=/path/to/Outdoors_Release/ditches/
```

Each launch file opens with a **KEY SETTINGS** block collecting the parameters normally tuned per
sequence (sequence path, replay rate, accumulation window, gyro-bias initialisation, loop-closure
and localizability toggles, recording); the remaining arguments are grouped by pipeline stage
below it.

Each launch file runs the full online pipeline — raw bag → `x_rio` (Doppler EKF) →
uncertainty-aware accumulation → `radar_graph_slam` scan matching and pose graph — and exposes
arguments to reproduce the paper's ablations, e.g.:

```bash
# Disable the x_rio odometry edge, keep only scan-matching edges
roslaunch radar_graph_slam radar_online_rover.launch enable_xrio_edge:=false

# Covariance-Intersection fusion of x_rio + scan-matching odometry for accumulation
roslaunch radar_graph_slam radar_online_rover.launch odometry_fusion_mode:=fused

# Legacy offline mode: pre-accumulated bag straight into scan matching
roslaunch radar_graph_slam radar_online_rover.launch use_online_accumulation:=false
```

Passing `use_online_accumulation:=false` replays a pre-accumulated bag straight into the back
end, which isolates the effect of the accumulation front end from the pose-graph back end (used
in the ablation study) and makes back-end comparisons reproducible, since the front end is then
frozen to identical recorded input on every run.

## Datasets

- **HeRCULES** and **SNAIL Radar** are public benchmarks; see the original publications for
  access. Both carry a single forward-facing radar.
- **Outdoors** (released with this work) is recorded from a platform carrying three 4D radars
  (two side-facing, one forward-facing), spanning open terrain, vegetation, ditches, and a covered
  indoor section. It is the multi-radar dataset supporting the accumulation study, since neither
  public benchmark carries more than one radar. Available on Zenodo (anonymized record):
  [10.5281/zenodo.21894059](https://doi.org/10.5281/zenodo.21894059).

No rosbags are distributed in this repository, including the demo bags that normally ship with the
upstream `x_rio` and `reve` packages — those remain available from the upstream projects linked
under [Acknowledgments](#acknowledgments). The `dataset_dir` / `rosbag` arguments of the upstream
demo launch files must be pointed at a bag you have downloaded.

## Results (summary)

Full tables and figures are in the paper. Headline numbers from the evaluation:

- Uncertainty-aware accumulation reduced scan-matching relative translation error by **67%** and
  **73%** on the two sequences on which it was ablated.
- The localizability-weighted edge covariance reduced absolute trajectory error by a further
  **23%** on the longest sequence evaluated (8.5 km).
- The system attains the lowest absolute trajectory error on **4 of 5 SNAIL Radar** sequences and
  **2 of 4 HeRCULES** sequences against all baselines compared, while every one of the four
  publicly available baselines diverges on at least one sequence.

## License

This repository is released under the **GNU General Public License v3.0** (see `LICENSE`), which
applies to the combined work as it incorporates GPLv3 components (`x_rio`, `radar_graph_slam`).
Some vendored third-party packages retain their own (permissive) licenses for standalone reuse:

| Package | License |
|---|---|
| `ndt_omp`, `fast_apdgicp`, `catkin_simple`, `barometer_bmp388` | BSD |
| `rpg_trajectory_evaluation` | MIT |
| Everything else (`x_rio`, `radar_graph_slam`/4DRadarSLAM fork, `radar_accumulator`, `rio_utils`, `reve`) | GPLv3 |

## Acknowledgments

This work builds on the following open-source projects:

- [x_rio](https://github.com/christopherdoer/rio) — radar-inertial odometry (C. Doer et al.)
- [4DRadarSLAM](https://github.com/zhuge2333/4DRadarSLAM) — radar pose-graph SLAM back end
- [ndt_omp](https://github.com/koide3/ndt_omp) — parallelized NDT/GICP
- [fast_apdgicp](https://github.com/SMRT-AIST) — adaptive-probability-distribution GICP
- Scan Context place recognition (Kim & Kim, 2018)
- g2o (Kümmerle et al., 2011)

## Citation

A full citation will be added once the manuscript is out of double-blind review. In the interim:

```bibtex
@article{anonymous2026radarslam,
  title   = {Uncertainty-Aware Scan Accumulation and Localizability-Weighted Pose Graph
             for Multi-Radar 4D Radar SLAM},
  author  = {Anonymous},
  note    = {Under double-blind review, IEEE Robotics and Automation Letters},
  year    = {2026}
}
```
