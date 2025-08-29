#include "basic_process_operations/func_base.h"

namespace vehicle
{
    namespace localization
    {
        namespace utils
        {
            template <typename T>
            void performRemovePoints(typename pcl::PointCloud<T>::Ptr &storage,
                                     typename pcl::PointCloud<T>::Ptr &points_to_remove)
            {
                auto start_time = std::chrono::high_resolution_clock::now();
                if (storage->empty() || points_to_remove->empty())
                {
                    ROS_DEBUG("[utils::performRemovePoints] Storage or points_to_remove is empty");
                    return;
                }

                const size_t batch_size = 2000;
                pcl::KdTreeFLANN<T> kdtree;
                kdtree.setInputCloud(storage);
                const float tolerance = 0.2f;

                std::unordered_set<int> indices_to_remove;
                for (size_t i = 0; i < points_to_remove->size(); i += batch_size)
                {
                    size_t end = std::min(i + batch_size, points_to_remove->size());
                    for (size_t j = i; j < end; ++j)
                    {
                        std::vector<int> indices(1);
                        std::vector<float> distances(1);
                        if (kdtree.nearestKSearch(points_to_remove->points[j], 1, indices, distances) > 0 &&
                            distances[0] <= tolerance * tolerance)
                        {
                            indices_to_remove.insert(indices[0]);
                        }
                    }
                }

                ROS_INFO("[utils::performRemovePoints] Found %zu matching points to remove", indices_to_remove.size());

                pcl::PointIndices::Ptr indices_to_keep(new pcl::PointIndices);
                for (size_t i = 0; i < storage->size(); ++i)
                {
                    if (indices_to_remove.find(i) == indices_to_remove.end())
                    {
                        indices_to_keep->indices.push_back(i);
                    }
                }

                pcl::ExtractIndices<T> extract;
                extract.setInputCloud(storage);
                extract.setIndices(indices_to_keep);
                extract.setNegative(false);
                extract.filter(*storage);

                auto end_time = std::chrono::high_resolution_clock::now();
                std::chrono::duration<double> duration = end_time - start_time;
                ROS_INFO("[utils::performRemovePoints] Removed %zu points, storage now %zu points, took %.2f seconds",
                         indices_to_remove.size(), storage->size(), duration.count());
            }

            template <typename T>
            void removePoints(typename pcl::PointCloud<T>::Ptr &storage,
                              typename pcl::PointCloud<T>::Ptr &points_to_remove,
                              std::mutex *mutex)
            {
                if (!storage || !points_to_remove)
                {
                    ROS_ERROR("[utils::removePoints] Null cloud pointer");
                    return;
                }
                if (points_to_remove->empty())
                {
                    ROS_DEBUG("[utils::removePoints] No points to remove");
                    return;
                }

                try
                {
                    if (mutex)
                    {
                        std::lock_guard<std::mutex> lock(*mutex);
                        performRemovePoints<T>(storage, points_to_remove);
                    }
                    else
                    {
                        performRemovePoints<T>(storage, points_to_remove);
                    }
                }
                catch (const std::exception &e)
                {
                    ROS_ERROR("[utils::removePoints] Exception: %s", e.what());
                }
            }

            template <typename T>
            typename pcl::PointCloud<T>::Ptr voxelGridFilter(
                const typename pcl::PointCloud<T>::Ptr &input_cloud,
                float leaf_size, std::mutex *mutex)
            {
                auto filter_impl = [&](const typename pcl::PointCloud<T>::Ptr &cloud)
                {
                    if (!cloud)
                    {
                        ROS_ERROR_STREAM("[utils::voxelGridFilter] Input cloud is null");
                        return typename pcl::PointCloud<T>::Ptr(nullptr);
                    }
                    if (cloud->empty())
                    {
                        ROS_WARN_STREAM("[utils::voxelGridFilter] Input cloud is empty");
                        return pcl::make_shared<pcl::PointCloud<T>>();
                    }
                    for (const auto &point : *cloud)
                    {
                        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                        {
                            ROS_ERROR_STREAM("[utils::voxelGridFilter] Cloud contains invalid points");
                            return typename pcl::PointCloud<T>::Ptr(nullptr);
                        }
                    }

                    typename pcl::PointCloud<T>::Ptr filtered(new pcl::PointCloud<T>());
                    pcl::VoxelGrid<T> voxel_grid;
                    voxel_grid.setInputCloud(cloud);
                    voxel_grid.setLeafSize(leaf_size, leaf_size, leaf_size);

                    try
                    {
                        voxel_grid.filter(*filtered);
                        ROS_DEBUG_STREAM("[utils::voxelGridFilter] Downsampled from " << cloud->size()
                                                                                      << " to " << filtered->size()
                                                                                      << " points with leaf_size=" << leaf_size);
                    }
                    catch (const std::exception &e)
                    {
                        ROS_ERROR_STREAM("[utils::voxelGridFilter] VoxelGrid filter failed: " << e.what());
                        return typename pcl::PointCloud<T>::Ptr(nullptr);
                    }
                    return filtered;
                };

                if (mutex)
                {
                    std::lock_guard<std::mutex> lock(*mutex);
                    return filter_impl(input_cloud);
                }
                else
                {
                    return filter_impl(input_cloud);
                }
            }

            bool isValidPose(const geometry_msgs::PoseWithCovarianceStamped &pose)
            {
                if (pose.header.frame_id.empty())
                {
                    return false;
                }

                const auto &p = pose.pose.pose.position;
                const auto &o = pose.pose.pose.orientation;
                if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z) ||
                    std::isnan(o.x) || std::isnan(o.y) || std::isnan(o.z) ||
                    std::isnan(o.w))
                {
                    return false;
                }

                return true;
            }

            bool getTransform(
                tf2_ros::Buffer &tf_buffer,
                const std::string &target_frame,
                const std::string &source_frame,
                geometry_msgs::TransformStamped &transform_stamped)
            {
                if (target_frame == source_frame)
                {
                    transform_stamped.header.stamp = ros::Time::now();
                    transform_stamped.header.frame_id = target_frame;
                    transform_stamped.child_frame_id = source_frame;
                    transform_stamped.transform.translation.x = 0.0;
                    transform_stamped.transform.translation.y = 0.0;
                    transform_stamped.transform.translation.z = 0.0;
                    transform_stamped.transform.rotation.x = 0.0;
                    transform_stamped.transform.rotation.y = 0.0;
                    transform_stamped.transform.rotation.z = 0.0;
                    transform_stamped.transform.rotation.w = 1.0;
                    ROS_INFO("Identity transform: %s to %s", target_frame.c_str(), source_frame.c_str());
                    return true;
                }

                try
                {
                    transform_stamped = tf_buffer.lookupTransform(target_frame, source_frame, ros::Time(0), ros::Duration(1.0));
                }
                catch (tf2::TransformException &ex)
                {
                    ROS_WARN("%s", ex.what());
                    ROS_ERROR("Please publish TF %s to %s", target_frame.c_str(), source_frame.c_str());
                    transform_stamped.header.stamp = ros::Time::now();
                    transform_stamped.header.frame_id = target_frame;
                    transform_stamped.child_frame_id = source_frame;
                    transform_stamped.transform.translation.x = 0.0;
                    transform_stamped.transform.translation.y = 0.0;
                    transform_stamped.transform.translation.z = 0.0;
                    transform_stamped.transform.rotation.x = 0.0;
                    transform_stamped.transform.rotation.y = 0.0;
                    transform_stamped.transform.rotation.z = 0.0;
                    transform_stamped.transform.rotation.w = 1.0;
                    return false;
                }
                return true;
            }

            // Explicit template instantiations
            template void performRemovePoints<pcl::PointXYZI>(pcl::PointCloud<pcl::PointXYZI>::Ptr &, pcl::PointCloud<pcl::PointXYZI>::Ptr &);
            template void removePoints<pcl::PointXYZI>(pcl::PointCloud<pcl::PointXYZI>::Ptr &, pcl::PointCloud<pcl::PointXYZI>::Ptr &, std::mutex *);
            template pcl::PointCloud<pcl::PointXYZI>::Ptr voxelGridFilter<pcl::PointXYZI>(
                const pcl::PointCloud<pcl::PointXYZI>::Ptr &, float, std::mutex *);

        } // namespace utils
    } // namespace localization
} // namespace vehicle