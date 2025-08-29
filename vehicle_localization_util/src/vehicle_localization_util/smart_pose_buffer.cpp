#include "vehicle_localization_util/smart_pose_buffer.h"

namespace vehicle
{
  namespace localization
  {
    namespace utils
    {
      SmartPoseBuffer::SmartPoseBuffer(
          const double &pose_timeout_sec,
          const double &pose_distance_tolerance_meters)
          : pose_timeout_sec_(pose_timeout_sec),
            pose_distance_tolerance_meters_(pose_distance_tolerance_meters)
      {
      }

      boost::optional<SmartPoseBuffer::InterpolateResult> SmartPoseBuffer::interpolate(
          const ros::Time &target_ros_time)
      {
        InterpolateResult result;

        {
          std::lock_guard<std::mutex> lock(mutex_);

          if (pose_buffer_.size() < 2)
          {
            ROS_INFO("pose_buffer_.size() < 2");
            return boost::none;
          }

          const ros::Time time_first = pose_buffer_.front()->header.stamp;
          const ros::Time time_last = pose_buffer_.back()->header.stamp;

          if (target_ros_time < time_first)
          {
            ROS_INFO("Mismatch between pose timestamp and current timestamp");
            return boost::none;
          }

          // [time_last < target_ros_time] is acceptable here.
          // It is possible that the target_ros_time (often sensor timestamp) is newer than the latest
          // timestamp of buffered pose (often EKF).
          // However, if the timestamp difference is too large,
          // it will later be rejected by validate_time_stamp_difference.

          // get the nearest poses
          result.old_pose = *pose_buffer_.front();
          for (const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &pose_cov_msg_ptr : pose_buffer_)
          {
            result.new_pose = *pose_cov_msg_ptr;
            const ros::Time pose_time_stamp = result.new_pose.header.stamp;
            if (pose_time_stamp > target_ros_time)
            {
              break;
            }
            result.old_pose = *pose_cov_msg_ptr;
          }
        }

        // check the time stamp
        const bool is_old_pose_valid = validate_time_stamp_difference(
            result.old_pose.header.stamp, target_ros_time, pose_timeout_sec_);
        const bool is_new_pose_valid = validate_time_stamp_difference(
            result.new_pose.header.stamp, target_ros_time, pose_timeout_sec_);

        // check the position jumping (ex. immediately after the initial pose estimation)
        const bool is_pose_diff_valid = validate_position_difference(
            result.old_pose.pose.pose.position, result.new_pose.pose.pose.position,
            pose_distance_tolerance_meters_);

        // all validations must be true
        if (!(is_old_pose_valid && is_new_pose_valid && is_pose_diff_valid))
        {
          return boost::none;
        }

        // interpolate the pose
        const geometry_msgs::PoseStamped interpolated_pose_msg =
            interpolate_pose(result.old_pose, result.new_pose, target_ros_time);
        result.interpolated_pose.header = interpolated_pose_msg.header;
        result.interpolated_pose.pose.pose = interpolated_pose_msg.pose;
        // This does not interpolate the covariance.
        // interpolated_pose.pose.covariance is always set to old_pose.covariance
        result.interpolated_pose.pose.covariance = result.old_pose.pose.covariance;
        return result;
      }

      void SmartPoseBuffer::push_back(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &pose_msg_ptr)
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pose_buffer_.empty())
        {
          // Check for non-chronological timestamp order
          // This situation can arise when replaying a rosbag multiple times
          const ros::Time end_time = pose_buffer_.back()->header.stamp;
          const ros::Time msg_time = pose_msg_ptr->header.stamp;
          if (msg_time < end_time)
          {
            // Clear the buffer if timestamps are reversed to maintain chronological order
            pose_buffer_.clear();
          }
        }
        pose_buffer_.push_back(pose_msg_ptr);
      }

      void SmartPoseBuffer::pop_old(const ros::Time &target_ros_time)
      {
        std::lock_guard<std::mutex> lock(mutex_);
        while (!pose_buffer_.empty())
        {
          if (pose_buffer_.front()->header.stamp >= target_ros_time)
          {
            break;
          }
          pose_buffer_.pop_front();
        }
      }

      void SmartPoseBuffer::clear()
      {
        std::lock_guard<std::mutex> lock(mutex_);
        pose_buffer_.clear();
      }

      bool SmartPoseBuffer::validate_time_stamp_difference(
          const ros::Time &target_time, const ros::Time &reference_time,
          const double time_tolerance_sec) const
      {
        const double dt = std::abs((target_time - reference_time).toSec());
        const bool success = dt < time_tolerance_sec;
        if (!success)
        {
          ROS_WARN(
              "Validation error. The reference time is %lf[sec], but the target time is %lf[sec]. The "
              "difference is %lf[sec] (the tolerance is %lf[sec]).",
              reference_time.toSec(), target_time.toSec(), dt, time_tolerance_sec);
        }
        return success;
      }

      bool SmartPoseBuffer::validate_position_difference(
          const geometry_msgs::Point &target_point, const geometry_msgs::Point &reference_point,
          const double distance_tolerance_m_) const
      {
        const double distance = norm(target_point, reference_point);
        const bool success = distance < distance_tolerance_m_;
        if (!success)
        {
          ROS_WARN(
              "Validation error. The distance from reference position to target position is %lf[m] (the "
              "tolerance is %lf[m]).",
              distance, distance_tolerance_m_);
        }
        return success;
      }
    } // namespace utils
  } // namespace localization
} // namespace vehicle
