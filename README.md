# Multi-4D-Radar SLAM with Uncertainty-Aware Scan Accumulation and Localizability-Weighted Pose-Graph Optimization

**Authors:** Louis-Thomas Roy<sup>1</sup>, Mohammed Shalaby<sup>2</sup>, and James Richard Forbes<sup>1</sup>

<sup>1</sup> [DECAR](https://www.decar.ca) (Dynamics, Estimation, and Control in Aerospace and Robotics), Department of
Mechanical Engineering, McGill University, Montreal, Canada. <sup>2</sup> Provectus Robotics Solutions Inc., Ottawa, Canada.

Accepted for publication in *IEEE Robotics and Automation Letters* (RA-L), December 2026. If you use this code,
please cite the paper ([Citation](#citation)). The supplementary material of the paper is
[doc/supplementary_material.pdf](doc/supplementary_material.pdf).

## Overview

Automotive-grade 4D FMCW radar is inexpensive, weather-robust, and returns tens to a few hundred
points per scan, which makes single-scan registration unreliable. This repository implements a
4D radar SLAM system built around two ideas:

1. **Uncertainty-aware scan accumulation** — every point accumulated into a scan-matching cloud
   carries a covariance formed from the radar sensor model *and* from the trajectory covariance
   of a radar-inertial EKF, compounded over the accumulation window by an adjoint recursion. The
   construction extends to any number of radars of differing orientation contributing to one
   cloud.
2. **Localizability-weighted scan-matching covariance** — a per-scan localizability matrix,
   built from the local surface normals of the registered cloud, shapes the covariance of each
   scan-matching pose-graph edge, so that each direction is weighted by how well the geometry
   constrains it.

The system is evaluated on the public HeRCULES and SNAIL Radar benchmarks and on the *Outdoors*
dataset (multi-radar recordings released alongside this work — see below).

## Pipeline

<p align="center">
  <img src="doc/pipeline.png" alt="System pipeline" width="640"/>
</p>
<p align="center"><em>Overview of the system (Fig. 2 of the paper).</em></p>

Raw radar and IMU feed a Doppler-inertial EKF **(a)**, whose relative pose and covariance drive
uncertainty-aware accumulation **(b)**. The accumulated cloud, carrying a per-point covariance, is
registered scan-to-scan **(c)**, where a localizability matrix shapes the covariance of the
resulting edge. Scan-matching edges, Doppler-inertial edges, and Scan-Context loop closures **(e)**
are optimized in a g2o pose graph **(d)**.

<p align="center">
  <img src="doc/accumulation_covariance.png" alt="Per-point covariance over an accumulated cloud" width="620"/>
</p>
<p align="center"><em>Per-point covariance ellipsoids over an accumulated cloud for (a) a uniform
covariance, (b) the sensor noise model alone, and (c) the proposed model, which compounds the
sensor term with the EKF trajectory covariance over the accumulation window (Fig. 1 of the paper).</em></p>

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
| `PARAMETERS.md` | Every parameter of the evaluated configuration, per platform (generated from the launch files). |
| `doc/supplementary_material.pdf` | Supplementary material of the paper (see [Supplementary material](#supplementary-material)). |

## Getting started

### 1. Prerequisites

- Ubuntu 20.04 and [ROS Noetic](http://wiki.ros.org/noetic/Installation) (desktop-full: the launch files open RViz), **or**
- Docker, which provides both (`docker/Dockerfile`, base image `osrf/ros:noetic-desktop-full`).

### 2. Dependencies

The Docker image installs all of them. For a native build:

```bash
sudo apt-get install build-essential cmake git gfortran \
    python3-catkin-tools python3-osrf-pycommon python3-rosdep python3-scipy python3-progressbar \
    libeigen3-dev libyaml-cpp-dev libgoogle-perftools4 libgoogle-perftools-dev \
    ros-noetic-libg2o ros-noetic-gtsam ros-noetic-geodesy ros-noetic-nmea-msgs \
    ros-noetic-pcl-ros ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-nodelet
export LIBRARY_PATH=/opt/ros/noetic/lib/x86_64-linux-gnu   # ros-noetic-gtsam's libraries (link step)
```

- `gfortran`: `radar_ego_velocity_estimator` compiles the bundled ODRPACK sources; `rosdep` does not install it.
- `LIBRARY_PATH`: without it, `radar_graph_slam` fails to link with `cannot find -lgtsam_unstable`.
- `rosdep install` prints `Cannot locate rosdep definition for [python-serial]` (`barometer_bmp388`, disabled by
  default); `-r` continues past it.

### 3. Download

Clone the repository into a folder `catkin_ws`, so that `catkin_ws/` holds `docker/`, `doc/`, `src/` and this README:

```bash
git clone https://github.com/decargroup/uncertainty-aware-4d-radar-slam.git catkin_ws
```

The upstream packages are included in the tree (no submodules). Alternatively, use *Code > Download ZIP* on the
repository page and unpack the archive into `catkin_ws`.

### 4. Build

With Docker (the workspace is bind-mounted, so host edits apply without rebuilding the image):

```bash
cd catkin_ws
docker build -t radar-slam docker/
xhost +local:docker
docker run -it --rm --name radar-slam --net=host \
    --env DISPLAY=$DISPLAY --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --volume "$(pwd)":/catkin_ws --volume /path/to/datasets:/data:ro \
    radar-slam
```

Inside the container (or natively, from `catkin_ws`):

```bash
cd /catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin build -j2 -p1
source devel/setup.bash
```

`-j2 -p1` limits memory: a fully parallel build can exhaust the RAM on the registration and pose-graph sources.
Headless: drop the three X-related options and pass `enable_rviz:=false` when launching.

### 5. Data

- ***Outdoors*** (three 4D radars, released with this work): L.-T. Roy, M. Shalaby, and J. R. Forbes, *Outdoors: A
  multi-radar 4D radar dataset*, Zenodo, 2026,
  [doi:10.5281/zenodo.22016545](https://doi.org/10.5281/zenodo.22016545).
- **HeRCULES** and **SNAIL Radar**: from their publications. Their 4D radars face forward; the evaluation uses the
  ARS548 stream of each (HeRCULES carries one ARS548 and a spinning radar, SNAIL Radar two 4D radars).

Each sequence is one directory (HeRCULES and SNAIL Radar: `radar0_config.yaml` only):

```
/path/to/datasets/Outdoors_Release/ditches/
├── data_ros1_radaronly.bag
├── radar0_config.yaml
├── radar1_config.yaml
├── radar2_config.yaml
└── ground_truth.tum
```

### 6. Run

One launch file per platform. `data_path` (with the trailing slash) and `T_init` are required; `T_init` is the
start-up standstill of the sequence, used for gyroscope calibration (values per sequence in
[PARAMETERS.md](PARAMETERS.md)).

```bash
# Outdoors (three radars)
roslaunch radar_graph_slam radar_online_rover.launch    data_path:=/data/Outdoors_Release/ditches/ T_init:=1.9
# HeRCULES
roslaunch radar_graph_slam radar_online_hercules.launch data_path:=/data/HeRCULES/Sports01/ T_init:=1.6
# SNAIL Radar
roslaunch radar_graph_slam radar_online_snail.launch    data_path:=/data/SNAIL/20240113_3/ T_init:=11.0
```

The bag is replayed at real time (`bag_rate` 1; faster replay drops clouds). RViz shows the accumulated cloud, the
estimated trajectory and the ground truth.

- The run is recorded to `<data_path>result.bag` (`record:=false` turns it off).
- Every run writes the processing time of each stage to `timing_<module>.csv` in its ROS log directory
  (`~/.ros/log/<run_id>/`; modules `x_rio`, `accumulator`, `preprocessing`, `scan_matching`, `graph`,
  `loop_closure`; see `rio_utils/timing_log.h`).

### 7. Parameters and ablations

All parameters of the evaluated configuration are in the launch files and, per platform, in
[PARAMETERS.md](PARAMETERS.md). Each launch file opens with a **KEY SETTINGS** block; the remaining arguments are
grouped by pipeline stage. The scale κ of the scan-matching covariance is `sm_fitness_cov_scale` (one value per
platform); the accumulation window is `accumulation_window`.

| Variant | Argument |
|---|---|
| Fitness-only scan-matching covariance (instead of the localizability matrix), with its own κ as in the paper's Table IV | `localizability_mode:=iso sm_fitness_cov_scale:=<κ_iso>` (κ_iso: 0.0096 *Outdoors*, 0.0025 HeRCULES, 0.0015 SNAIL Radar) |
| Registration with the sensor covariance only (no trajectory term) | `use_traj_cov:=false` |
| Loop closure off | `enable_loop_closure:=false` |
| Accumulation window [s] | `accumulation_window:=4.0` |
| *Outdoors*, front radar only | `radar_topics:='["/radar2"]'` |
| No x_rio odometry edge (scan-matching edges only) | `enable_xrio_edge:=false` |
| Covariance-intersection fusion of x_rio and scan-matching odometry for accumulation | `odometry_fusion_mode:=fused` |
| Pre-accumulated bag straight into scan matching (`radar_bag`) | `use_online_accumulation:=false` |

## Supplementary material

[doc/supplementary_material.pdf](doc/supplementary_material.pdf): further ablations of the back end, the correlation
between the two odometry edges, the effect of the radar set and the runtime per stage.

## Results (summary)

From the conclusion of the paper:

> The trajectory term makes the per-point covariance more consistent, lowering the normalized NEES of the
> accumulated points from 3.39 to 1.59, but does not improve accuracy. With loop closure disabled, the
> localizability covariance gives a lower relative translation error than a fitness-only covariance on 12 of 16
> sequences. The lowest absolute trajectory error among the compared methods is attained on four of five SNAIL
> Radar and one of four HeRCULES sequences, and on every sequence against the baselines executed here.

<p align="center">
  <img src="doc/nees_age.png" alt="Normalized NEES of the accumulated points against their age" width="620"/>
</p>
<p align="center"><em>Normalized NEES of the accumulated points against their age in the 2 s window, per
benchmark, with the sensor model alone and with the trajectory term. A consistent covariance gives 1
(Fig. 4 of the paper).</em></p>

## License

Copyright (C) 2026 DECAR, McGill University. The upstream packages under `src/` keep their authors' copyright and
licence (table below).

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

No rosbags are distributed in this repository, including the demo bags that normally ship with the
upstream `x_rio` and `reve` packages — those remain available from the upstream projects above.

## Citation

The paper (the DOI will be added once IEEE assigns it):

```bibtex
@article{roy2026radarslam,
  title   = {Multi-4D-Radar SLAM with Uncertainty-Aware Scan Accumulation and
             Localizability-Weighted Pose-Graph Optimization},
  author  = {Roy, Louis-Thomas and Shalaby, Mohammed and Forbes, James Richard},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2026},
  note    = {Accepted December 2026, to appear}
}
```

The *Outdoors* dataset:

```bibtex
@dataset{roy2026outdoors,
  author    = {Roy, Louis-Thomas and Shalaby, Mohammed and Forbes, James Richard},
  title     = {Outdoors: A Multi-Radar {4D} Radar Dataset},
  year      = {2026},
  publisher = {Zenodo},
  doi       = {10.5281/zenodo.22016545}
}
```
