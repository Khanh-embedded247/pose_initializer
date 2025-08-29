#ifndef PNKX_MONTE_H_
#define PNKX_MONTE_H_

#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <pclomp/ndt_omp.h>
#include <mutex>
#include <chrono>
#include <tuple>

#include <vehicle_localization_util/tree_structured_parzen_estimator.hpp>
#include <vehicle_localization_util/util_func.h>

namespace vehicle::localization::monte
{
  using PointT = pcl::PointXYZI;

  /**
   * @brief Configuration parameters for Monte Carlo localization.
   */
  struct Parameters
  {
    struct Frame
    {
      /// Name of the global map frame
      std::string map_frame;
    } frame;

    struct InitialPoseEstimation
    {
      /// Number of particles to sample during Monte Carlo alignment
      int64_t particles_num;

      /// Number of startup trials before convergence check
      int64_t n_startup_trials;
    } initial_pose_estimation;
  };

  /**
   * @brief Representation of a single particle used during Monte Carlo search.
   */
  struct Particle
  {
    geometry_msgs::Pose initial_pose;  ///< Sampled initial pose
    geometry_msgs::Pose result_pose;   ///< Optimized pose after alignment
    double score;                      ///< Alignment score
    int iteration_num;                 ///< Number of iterations required

    Particle(const geometry_msgs::Pose& initial_pose_in,
             const geometry_msgs::Pose& result_pose_in,
             double score_in,
             int iteration_num_in)
      : initial_pose(initial_pose_in),
        result_pose(result_pose_in),
        score(score_in),
        iteration_num(iteration_num_in) {}
  };

  /**
   * @brief Lookup a transform between two frames using a TF buffer.
   *
   * @param[in] tf_buffer The TF2 buffer instance.
   * @param[in] target_frame Target frame name.
   * @param[in] source_frame Source frame name.
   * @param[out] transform Output transform.
   * @return true if the transform is found and valid, false otherwise.
   */
  bool getTransform(tf2_ros::Buffer& tf_buffer,
                    const std::string& target_frame,
                    const std::string& source_frame,
                    geometry_msgs::TransformStamped& transform);

  /**
   * @brief Check validity of a pose message.
   *
   * @param[in] pose Pose with covariance to validate.
   * @return true if pose is valid, false otherwise.
   */
  bool isValidPose(const geometry_msgs::PoseWithCovarianceStamped& pose);

  /**
   * @brief Perform Monte Carlo alignment using a Tree-structured Parzen Estimator (TPE).
   *
   * Samples multiple particles around the initial pose and evaluates them using
   * NDT (Normal Distributions Transform) to find the best alignment.
   *
   * @param[in,out] ndt_ptr Shared pointer to an NDT-OMP instance for scan matching.
   * @param[in] initial_pose_with_cov Initial pose estimate with covariance.
   * @param[in] params Algorithm parameters.
   * @param[in] marker_pub Publisher for visualization markers.
   * @param[in] point_cloud_pub Publisher for debug/particle point clouds.
   * @return Tuple containing the best aligned pose with covariance and the associated score.
   */
  std::tuple<geometry_msgs::PoseWithCovarianceStamped, double>
  alignUsingMonteCarloTPE(
      std::shared_ptr<pclomp::NormalDistributionsTransform<PointT, PointT>>& ndt_ptr,
      const geometry_msgs::PoseWithCovarianceStamped& initial_pose_with_cov,
      const Parameters& params,
      ros::Publisher& marker_pub,
      ros::Publisher& point_cloud_pub);

} // namespace vehicle::localization::monte

#endif // PNKX_MONTE_H_
