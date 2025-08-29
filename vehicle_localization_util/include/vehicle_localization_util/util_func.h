#ifndef VEHICLE_LOCALIZATION_UTIL_UTIL_FUNC_H
#define VEHICLE_LOCALIZATION_UTIL_UTIL_FUNC_H

#include <tf2_eigen/tf2_eigen.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <boost/array.hpp>
#include <algorithm>
#include <cmath>
#include <deque>
#include <random>
#include <string>
#include <vector>

namespace vehicle
{
  namespace localization
  {
    namespace utils
    {
      using RowMatrixXd = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
      std_msgs::ColorRGBA exchange_color_crc(double x);

      double calc_diff_for_radian(const double lhs_rad, const double rhs_rad);

      // x: roll, y: pitch, z: yaw
      geometry_msgs::Vector3 get_rpy(const geometry_msgs::Pose &pose);
      geometry_msgs::Vector3 get_rpy(const geometry_msgs::PoseStamped &pose);
      geometry_msgs::Vector3 get_rpy(const geometry_msgs::PoseWithCovarianceStamped &pose);

      geometry_msgs::Quaternion rpy_rad_to_quaternion(
          const double r_rad, const double p_rad, const double y_rad);
      geometry_msgs::Quaternion rpy_deg_to_quaternion(
          const double r_deg, const double p_deg, const double y_deg);

      geometry_msgs::Twist calc_twist(
          const geometry_msgs::PoseStamped &pose_a, const geometry_msgs::PoseStamped &pose_b);

      geometry_msgs::PoseStamped interpolate_pose(
          const geometry_msgs::PoseStamped &pose_a, const geometry_msgs::PoseStamped &pose_b,
          const ros::Time &time_stamp);

      geometry_msgs::PoseStamped interpolate_pose(
          const geometry_msgs::PoseWithCovarianceStamped &pose_a,
          const geometry_msgs::PoseWithCovarianceStamped &pose_b, const ros::Time &time_stamp);

      Eigen::Affine3d pose_to_affine3d(const geometry_msgs::Pose &ros_pose);
      Eigen::Matrix4f pose_to_matrix4f(const geometry_msgs::Pose &ros_pose);
      geometry_msgs::Pose matrix4f_to_pose(const Eigen::Matrix4f &eigen_pose_matrix);
      Eigen::Vector3d point_to_vector3d(const geometry_msgs::Point &ros_pos);
      Eigen::Map<const RowMatrixXd> make_eigen_covariance(const boost::array<double, 36> &covariance);
      template <class T>
      T transform(const T &input, const geometry_msgs::TransformStamped &transform)
      {
        T output;
        tf2::doTransform<T>(input, output, transform);
        return output;
      }

      double norm(const geometry_msgs::Point &p1, const geometry_msgs::Point &p2);

      void output_pose_with_cov_to_log(
          const std::string &prefix,
          const geometry_msgs::PoseWithCovarianceStamped &pose_with_cov);

    } // namespace utils
  } // namespace localization
} // namespace vehicle

#endif // VEHICLE_LOCALIZATION_UTIL_UTIL_FUNC_H