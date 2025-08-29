# Monte Carlo Localization Node (`monte.cpp`)

This node provides a **Monte Carlo localization service** using LiDAR data and a preloaded map in the **ENU frame**.

---

## 1. Overview

The node subscribes once to the **`/map_enu`** topic to get the reference map, which is used as the **input target** for point cloud registration.  
Then, it continuously subscribes to a **LiDAR point cloud topic** to use as the **input source**.  

A **ROS service** is exposed to trigger Monte Carlo localization based on the LiDAR scan and the preloaded map.

---

## 2. Subscribed Topics

- **`/map_enu`** (`sensor_msgs/PointCloud2`)  
  Receives the global reference map. The callback is executed **only once** to set the target point cloud for registration.

- **`/lidar_points`** (`sensor_msgs/PointCloud2`)  
  Receives LiDAR point cloud data. This data is used as the **input source** for localization.

---

## 3. Published Topics

- **`/monte_pose`** (`geometry_msgs/PoseWithCovarianceStamped`)  
  Publishes the estimated pose of the robot after Monte Carlo localization.

---

## 4. Services

- **`/compute_monte`** (`custom_msgs/MonteRequest`) → `custom_msgs/MonteResponse`  
  Triggers the Monte Carlo localization computation.  
  - **Request**: contains any necessary parameters (e.g., initial guess).  
  - **Response**: returns success flag and the estimated pose.

---

## 5. Parameters

- **`map_topic`** (default: `/map_enu`)  
  The topic name for the map point cloud.  

- **`lidar_topic`** (default: `/lidar_points`)  
  The topic name for LiDAR input.  

- **`registration_method`** (default: `NDT`)  
  The algorithm used for point cloud registration.  

---

## 6. Workflow

1. Node starts and subscribes to **`/map_enu`**.  
   - Once the map is received, it is stored and set as the registration **input target**.  

2. Node subscribes continuously to **LiDAR scans**.  
   - Each new scan is set as the registration **input source**.  

3. When a **service call** is made to `/compute_monte`:  
   - The registration between LiDAR scan and map is performed.  
   - The pose is computed and published to `/monte_pose`.  
   - Service response is returned with success status and estimated pose.  

---

## 7. Example Usage

### Run the node
```bash
roslaunch pose_initializer pose_initializer
