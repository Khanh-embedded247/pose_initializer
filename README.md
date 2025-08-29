# Vehicle Localization Modules

## Overview
This repository contains two core packages for **vehicle localization** in autonomous driving and robotics projects:

1. **pose_initializer**  
   A ROS node that subscribes to a LiDAR map (`/map_enu`) and live LiDAR scans (`/velodyne_points`) to initialize the vehicle's pose.  
   It uses **Normal Distributions Transform (NDT)** combined with a **Monte Carlo Tree-structured Parzen Estimator (TPE)** to provide robust global localization.

2. **vehicle_localization_util**  
   A set of reusable C++ utilities that support localization pipelines.  
   It includes mathematical helpers, probabilistic sampling functions, covariance visualization, and thread-safe pose buffering.

Together, these packages form a flexible and extensible localization framework.

---

## Features

### pose_initializer
- Subscribes to:
  - **`/map_enu`** (once) → used as target point cloud.
  - **`/velodyne_points`** (continuous) → used as source cloud.
- Runs **NDT alignment** between source and target.
- Provides **Monte Carlo service** (`/monte_align_srv`) to refine initial pose estimation.
- Publishes:
  - `/initialpose` with covariance.
  - `/aligned_points_monte` for visualization.
  - `monte_markers` for RViz diagnostics.
- Supports TF transformations (`base_link` ↔ `enu`).

### vehicle_localization_util
- **Monte Carlo localization**:
  - Sampling and optimization with **Tree-structured Parzen Estimator (TPE)**.
- **Mathematical utilities**:
  - Eigen-based matrix/pose types (`matrix_type.h`).
  - Transformation and update helpers (`func_base.h`, `util_func.h`).
- **Pose buffering**:
  - `SmartPoseBuffer` for thread-safe pose history with interpolation.
- **Covariance visualization**:
  - `covariance_ellipse.h` to generate 2D uncertainty ellipses and RViz markers.
- **Point cloud utilities**:
  - Voxel grid filtering.
  - Update functions for dynamic maps.

---

### Applications

* Autonomous driving: robust global pose initialization before tracking.

* Robotics: Monte Carlo–based localization in GNSS-denied environments.

* Research: testing advanced sampling strategies for global localization.

* Diagnostics: visualize covariance ellipses and alignment markers in RViz.