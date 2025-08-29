#ifndef VEHICLE_LOCALIZATION_UTIL_COVARIANCE_ELLIPSE_HPP_
#define VEHICLE_LOCALIZATION_UTIL_COVARIANCE_ELLIPSE_HPP_

#include <Eigen/Dense>
#include <tf/tf.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <vector>

namespace vehicle::localization::utils
{

/**
 * @brief Representation of a 2D covariance ellipse in the XY-plane.
 */
struct Ellipse
{
  double long_radius;                  ///< Length of the major axis (scaled by covariance).
  double short_radius;                 ///< Length of the minor axis (scaled by covariance).
  double yaw;                          ///< Orientation of the ellipse in radians.
  Eigen::Matrix2d P;                   ///< 2x2 covariance matrix projected on XY-plane.
  double size_lateral_direction;       ///< Scaling factor in the lateral direction.
};

/**
 * @brief Compute the 2D covariance ellipse from a given pose with covariance.
 * 
 * This function extracts the XY covariance submatrix, computes its eigenvalues/eigenvectors,
 * and returns the corresponding ellipse parameters.
 * 
 * @param pose_with_covariance Pose with covariance input.
 * @param scale Scaling factor applied to the covariance for visualization.
 * @return Ellipse The computed ellipse parameters.
 */
Ellipse calculate_xy_ellipse(
  const geometry_msgs::PoseWithCovariance &pose_with_covariance, 
  double scale);

/**
 * @brief Create a visualization marker representing a covariance ellipse.
 * 
 * This function converts an ellipse into a ROS visualization_msgs::Marker
 * for visualization in RViz or similar tools.
 * 
 * @param ellipse The computed ellipse parameters.
 * @param header ROS message header (frame_id, timestamp).
 * @param pose_with_covariance Pose with covariance associated with the ellipse.
 * @return visualization_msgs::Marker The marker representing the ellipse.
 */
visualization_msgs::Marker create_ellipse_marker(
  const Ellipse &ellipse, 
  const std_msgs::Header &header,
  const geometry_msgs::PoseWithCovariance &pose_with_covariance);

} // namespace vehicle::localization::utils

#endif // VEHICLE_LOCALIZATION_UTIL_COVARIANCE_ELLIPSE_HPP_
