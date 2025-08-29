#ifndef POSE_INITIALIZER_H
#define POSE_INITIALIZER_H

/**
 * @file pose_initializer.h
 * @brief Vehicle pose initialization system using Monte Carlo localization and NDT registration.
 * 
 * This module provides robust initial pose estimation for autonomous vehicles by combining
 * Monte Carlo sampling techniques with Normal Distributions Transform (NDT) point cloud
 * registration. The system operates by:
 * 
 * Key Functionality:
 * - Subscribes to static map data (map_enu topic) for target reference cloud
 * - Continuously processes LiDAR sensor data for real-time source cloud updates  
 * - Configures and optimizes pclomp::NormalDistributionsTransform for efficient registration
 * - Implements Monte Carlo pose initialization service for probabilistic pose estimation
 * - Provides visualization markers and aligned point cloud publishing for debugging
 
 * Performance Considerations:
 * - OpenMP-accelerated NDT implementation for multi-core processing
 * - Configurable voxel grid downsampling for computational efficiency
 * - Optimized point cloud memory management with smart pointers
 * 
 * @author [Đặng Đình Khánh]
 * @version 1.2
 * @date [2/9/2025]
 * 
 * @dependencies
 * - ROS (Robot Operating System) middleware
 * - PCL (Point Cloud Library) for 3D data processing
 * - pclomp for optimized NDT registration
 * - TF2 for coordinate frame transformations
 * 
 */

#include <ros/ros.h>
#include <mutex>
#include <atomic>
#include <memory>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <visualization_msgs/MarkerArray.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "pclomp/ndt_omp.h"
#include "basic_process_operations/monte_carlo.h"
#include "vehicle_localization_util/PoseWithCovarianceStamped.h"

/**
 * @class Pose_Initializer
 * @brief Advanced pose initialization system for autonomous vehicle localization.
 * 
 * This class implements a sophisticated pose initialization algorithm that combines
 * Monte Carlo sampling with Normal Distributions Transform (NDT) registration to
 * provide accurate initial pose estimates for vehicle localization systems.
 * 
 * The system is designed for real-time operation in autonomous driving scenarios
 * where accurate initial pose estimation is critical for subsequent localization
 * and navigation tasks.
 */
class Pose_Initializer {
    using PointT = pcl::PointXYZI;  ///< Point type with intensity information

public:
    /**
     * @brief Constructor - Initializes the pose initialization system.
     * @param nh Main ROS node handle for standard operations
     * @param private_nh Private node handle for parameter loading and private topics
     * 
     * Sets up all ROS interfaces, configures NDT registration parameters,
     * and initializes Monte Carlo sampling configuration based on ROS parameters.
     */
    Pose_Initializer(ros::NodeHandle nh, ros::NodeHandle private_nh);
    
    /**
     * @brief Destructor - Ensures clean shutdown of all system resources.
     */
    ~Pose_Initializer();


    Pose_Initializer(const Pose_Initializer&) = delete;            ///< Copy constructor deleted
    Pose_Initializer& operator=(const Pose_Initializer&) = delete; ///< Copy assignment deleted

private:
    // ROS Infrastructure
    ros::NodeHandle nh_;        
    ros::NodeHandle private_nh_; 

    // Publishers
    ros::Publisher points_monte_aligned_pub_; ///< Publishes aligned point clouds for visualization
    ros::Publisher marker_pub_;               ///< Publishes visualization markers
    ros::Publisher init_monte_;               ///< Publishes initialization results

    // Subscribers  
    ros::Subscriber points_target_sub_;  ///< Subscribes to map_enu (target/reference cloud)
    ros::Subscriber points_source_sub_;  ///< Subscribes to LiDAR points (source cloud)

    // Services
    ros::ServiceServer first_point_server_; ///< Service server for pose initialization requests

    // Transform Management
    tf2_ros::Buffer tfBuffer;        
    tf2_ros::TransformListener tfListener;

    // Data Management & Synchronization
    std::mutex monte_init_;                        ///< Mutex for Monte Carlo operation protection
    pcl::PointCloud<PointT>::Ptr transformed_cloud_; ///< Workspace for transformed point clouds
    pcl::PointCloud<PointT>::Ptr cloud_target_;      ///< Target/reference point cloud (map)

    // Configuration Parameters
    std::string map_frame_;              ///< Reference frame for map coordinates
    int temp_n_startup_trials_;          ///< Number of Monte Carlo trials for initialization
    int temp_particles_num_;             ///< Number of particles in Monte Carlo sampling
    float filter_point_;                 ///< Point filtering threshold
    double downsample_resolution_;       ///< Voxel grid downsampling resolution
    std::atomic<bool> map_loaded_{false}; ///< Thread-safe flag indicating map availability

    // Registration Engine
    /// OpenMP-optimized NDT registration object for efficient pose alignment
    std::shared_ptr<pclomp::NormalDistributionsTransform<PointT, PointT>> object_pre_;

    // Monte Carlo Configuration
    vehicle::localization::monte::Parameters params_; ///< Monte Carlo algorithm parameters

    // System Setup Methods
    void setupPublishers();  ///< Configures all ROS publishers
    void setupSubscribers(); ///< Configures all ROS subscribers  
    void setupServices();    ///< Configures ROS service servers

    // Data Processing Callbacks
    /**
     * @brief Processes incoming map/target point cloud data.
     * @param points_msg ROS PointCloud2 message containing map data
     * 
     * This callback is typically called once during system initialization
     * to load the reference map for subsequent pose initialization operations.
     */
    void point_target_callback(const sensor_msgs::PointCloud2ConstPtr &points_msg);
    
    /**
     * @brief Processes incoming LiDAR sensor data.
     * @param points_msg ROS PointCloud2 message containing sensor scan data
     * 
     * Continuously processes sensor data for real-time pose estimation
     * when initialization service is requested.
     */
    void points_source_callback(const sensor_msgs::PointCloud2ConstPtr &points_msg);

    // Service Interface
    /**
     * @brief Main service callback for pose initialization requests.
     * @param req Service request containing initialization parameters
     * @param res Service response containing estimated pose with covariance
     * @return true if initialization successful, false otherwise
     * 
     * Executes the complete Monte Carlo pose initialization pipeline:
     * 1. Validates system readiness (map loaded, sensor data available)
     * 2. Performs Monte Carlo sampling within specified search space
     * 3. Evaluates candidate poses using NDT registration
     * 4. Returns best pose estimate with uncertainty quantification
     */
    bool serviceInit(vehicle_localization_util::PoseWithCovarianceStamped::Request &req,
                     vehicle_localization_util::PoseWithCovarianceStamped::Response &res);
};

#endif // POSE_INITIALIZER_H