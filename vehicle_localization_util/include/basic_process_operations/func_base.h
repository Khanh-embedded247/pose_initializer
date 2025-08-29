#pragma once
/**
 * @file func_base.hpp
 * @brief Utility functions for point cloud processing and localization tasks.
 *
 * This header provides generic utility functions to support autonomous vehicle
 * localization, including point cloud filtering, removal, and pose/transform validation.
 *
 * @author
 * @date
 * @license MIT (or your preferred license)
 */

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/voxel_grid.h>
#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <tf2_ros/transform_listener.h>
#include <mutex>
#include <unordered_set>
#include <chrono>
namespace vehicle
{
    namespace localization
    {
        namespace utils
        {

            /**
             * @brief Remove specific points from a storage point cloud.
             *
             * @tparam T Point type (e.g., pcl::PointXYZ, pcl::PointXYZI).
             * @param[in,out] storage Cloud from which points will be removed.
             * @param[in] points_to_remove Cloud containing points to remove.
             */
            template <typename T>
            void performRemovePoints(
                typename pcl::PointCloud<T>::Ptr &storage,
                typename pcl::PointCloud<T>::Ptr &points_to_remove);

            /**
             * @brief Thread-safe version of PerformRemovePoints().
             *
             * @tparam T Point type.
             * @param[in,out] storage Cloud from which points will be removed.
             * @param[in] points_to_remove Cloud containing points to remove.
             * @param[in] mutex Optional mutex for thread safety.
             */
            template <typename T>
            void removePoints(
                typename pcl::PointCloud<T>::Ptr &storage,
                typename pcl::PointCloud<T>::Ptr &points_to_remove,
                std::mutex *mutex = nullptr);

            /**
             * @brief Apply voxel grid downsampling to a point cloud.
             *
             * @tparam T Point type.
             * @param[in] input_cloud Input cloud to filter.
             * @param[in] leaf_size Leaf size for voxel grid filter.
             * @param[in] mutex Optional mutex for thread safety.
             * @return Downsampled point cloud.
             */
            template <typename T>
            typename pcl::PointCloud<T>::Ptr voxelGridFilter(
                const typename pcl::PointCloud<T>::Ptr &input_cloud,
                float leaf_size,
                std::mutex *mutex = nullptr);

            /**
             * @brief Check if a pose message contains valid data.
             *
             * @param pose Pose with covariance to validate.
             * @return true if pose is valid, false otherwise.
             */
            bool isValidPose(const geometry_msgs::PoseWithCovarianceStamped &pose);

            /**
             * @brief Get a transform between two frames using a tf2 buffer.
             *
             * @param[in] tf_buffer tf2 buffer reference.
             * @param[in] target_frame Target coordinate frame.
             * @param[in] source_frame Source coordinate frame.
             * @param[out] transform_stamped Resulting transform.
             * @return true if transform is available and valid, false otherwise.
             */
            bool getTransform(
                tf2_ros::Buffer &tf_buffer,
                const std::string &target_frame,
                const std::string &source_frame,
                geometry_msgs::TransformStamped &transform_stamped);

        } // namespace utils
    } // namespace localization
} // namespace vehicle
