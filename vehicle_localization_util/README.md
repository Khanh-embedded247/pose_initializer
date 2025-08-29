# vehicle_localization_util

## Overview
`vehicle_localization_util` is a utility package designed to support **vehicle localization** in robotics/ADAS projects.  
It provides helper functions, mathematical utilities, probabilistic sampling, and visualization tools to integrate with ROS and PCL-based localization pipelines (e.g., LiDAR-based Monte Carlo initialization, NDT scan-matching, covariance visualization, etc.).

The package is modular and can be reused across different localization nodes (e.g., pose initialization, EKF/UKF estimators, diagnostics).

---

## Features

- **Monte Carlo Localization Support**
  - Implements **Tree-structured Parzen Estimator (TPE)** based sampling.
  - Provides particle initialization, resampling, and scoring functions.
  - Used for robust global pose initialization with LiDAR maps.

- **Mathematical Utilities**
  - Defines custom matrix/pose types (`matrix_type.h`) using Eigen.
  - Provides functions for coordinate transformations and basic math helpers (`func_base.h`, `util_func.h`).

- **Pose Buffering**
  - `SmartPoseBuffer`: thread-safe pose history buffer with interpolation and validation logic.
  - Useful for synchronizing asynchronous sensor data (e.g., GNSS, LiDAR, IMU).

- **Covariance Visualization**
  - `covariance_ellipse.h`: Computes **2D covariance ellipses** from a `PoseWithCovariance`.
  - Provides RViz markers for uncertainty visualization.

- **Utility Functions**
  - Time & position difference checks.
  - Conversion helpers between ROS and Eigen.
  - Update pointcloud utilities.

---

## Package Structure
``` bash
vehicle_localization_util/
├── include/vehicle_localization_util/
│ ├── monte_carlo.h # Monte Carlo alignment and sampling
│ ├── func_base.h # General math utilities
│ ├── util_func.h # ROS/Eigen helper utilities
│ ├── tree_structured_parzen_estimator.hpp # TPE sampling algorithm
│ ├── matrix_type.h # Custom Eigen typedefs
│ ├── covariance_ellipse.h # Covariance ellipse computation & markers
│ └── smart_pose_buffer.h # Thread-safe pose buffer with interpolation
interpolation
```
## Applications

This package can be used in:

* Pose initialization nodes (e.g., LiDAR global localization).

* State estimators (EKF/UKF) for handling covariance and pose buffering.

* Diagnostics (visualizing uncertainty in RViz).

* Research (testing different sampling strategies for localization).

## Authors

Developed by Khanh247 Embedded.
For contributions, bug reports, or feature requests, please open an issue
.