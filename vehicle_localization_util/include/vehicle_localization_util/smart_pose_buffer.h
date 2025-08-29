#ifndef VEHICLE_LOCALIZATION_UTIL_SMART_POSE_BUFFER_H
#define VEHICLE_LOCALIZATION_UTIL_SMART_POSE_BUFFER_H

#include "vehicle_localization_util/util_func.h"

#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <boost/optional.hpp>

#include <deque>
#include <mutex>

namespace vehicle
{
  namespace localization
  {
    namespace utils
    {
      class SmartPoseBuffer
      {
      private:
        using PoseWithCovarianceStamped = geometry_msgs::PoseWithCovarianceStamped;

      public:
        struct InterpolateResult
        {
          PoseWithCovarianceStamped old_pose;
          PoseWithCovarianceStamped new_pose;
          PoseWithCovarianceStamped interpolated_pose;
        };

        SmartPoseBuffer() = delete;
        SmartPoseBuffer(
            const double &pose_timeout_sec,
            const double &pose_distance_tolerance_meters);

        boost::optional<InterpolateResult> interpolate(const ros::Time &target_ros_time);

        void push_back(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &pose_msg_ptr);

        void pop_old(const ros::Time &target_ros_time);

        void clear();

      private:
        std::deque<geometry_msgs::PoseWithCovarianceStamped::ConstPtr> pose_buffer_;
        std::mutex mutex_; // This mutex is for pose_buffer_

        const double pose_timeout_sec_;
        const double pose_distance_tolerance_meters_;

        [[nodiscard]] bool validate_time_stamp_difference(
            const ros::Time &target_time, const ros::Time &reference_time,
            const double time_tolerance_sec) const;
        [[nodiscard]] bool validate_position_difference(
            const geometry_msgs::Point &target_point,
            const geometry_msgs::Point &reference_point, const double distance_tolerance_m_) const;
      };
    } // namespace utils
  } // namespace localization
} // namespace vehicle

#endif // VEHICLE_LOCALIZATION_UTIL_SMART_POSE_BUFFER_H