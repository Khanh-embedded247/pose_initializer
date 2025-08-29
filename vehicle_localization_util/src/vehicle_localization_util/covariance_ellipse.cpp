#include "vehicle_localization_util/covariance_ellipse.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <algorithm>

namespace vehicle
{
  namespace localization
  {
    namespace utils
    {

      Ellipse calculate_xy_ellipse(
          const geometry_msgs::PoseWithCovariance &pose_with_covariance, const double scale)
      {
        // input geometry_msgs::PoseWithCovariance contain 6x6 matrix
        Eigen::Matrix2d xy_covariance;
        const auto cov = pose_with_covariance.covariance;
        xy_covariance(0, 0) = cov[0 * 6 + 0];
        xy_covariance(0, 1) = cov[0 * 6 + 1];
        xy_covariance(1, 0) = cov[1 * 6 + 0];
        xy_covariance(1, 1) = cov[1 * 6 + 1];

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigensolver(xy_covariance);

        Ellipse ellipse;

        // eigen values and vectors are sorted in ascending order
        ellipse.long_radius = scale * std::sqrt(eigensolver.eigenvalues()(1));
        ellipse.short_radius = scale * std::sqrt(eigensolver.eigenvalues()(0));

        // principal component vector
        const Eigen::Vector2d pc_vector = eigensolver.eigenvectors().col(1);
        ellipse.yaw = std::atan2(pc_vector.y(), pc_vector.x());

        // ellipse size along lateral direction (body-frame)
        ellipse.P = xy_covariance;
        const double yaw_vehicle = tf::getYaw(pose_with_covariance.pose.orientation);
        const Eigen::Matrix2d &p_inv = ellipse.P.inverse();
        Eigen::MatrixXd e(2, 1);
        e(0, 0) = std::cos(yaw_vehicle);
        e(1, 0) = std::sin(yaw_vehicle);
        const double d = std::sqrt((e.transpose() * p_inv * e)(0, 0) / p_inv.determinant());
        ellipse.size_lateral_direction = scale * d;

        return ellipse;
      }

      visualization_msgs::Marker create_ellipse_marker(
          const Ellipse &ellipse, const std_msgs::Header &header,
          const geometry_msgs::PoseWithCovariance &pose_with_covariance)
      {
        tf2::Quaternion quat;
        quat.setEuler(0, 0, ellipse.yaw);

        const double ellipse_long_radius = std::min(ellipse.long_radius, 30.0);
        const double ellipse_short_radius = std::min(ellipse.short_radius, 30.0);
        visualization_msgs::Marker marker;
        marker.header = header;
        marker.ns = "error_ellipse";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose = pose_with_covariance.pose;
        marker.pose.orientation = tf2::toMsg(quat);
        marker.scale.x = ellipse_long_radius * 2;
        marker.scale.y = ellipse_short_radius * 2;
        marker.scale.z = 0.01;
        marker.color.a = 0.1;
        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        return marker;
      }

    } // namespace utils
  } // namespace localization
} // namespace vehicle
