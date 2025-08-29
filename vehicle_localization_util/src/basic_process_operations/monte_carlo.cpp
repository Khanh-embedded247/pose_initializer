
#include <basic_process_operations/monte_carlo.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.h>

namespace vehicle::localization::monte
{
    bool getTransform(
        tf2_ros::Buffer &tf_buffer, const std::string &target_frame,
        const std::string &source_frame, geometry_msgs::TransformStamped &transform)
    {
        try
        {
            transform = tf_buffer.lookupTransform(target_frame, source_frame, ros::Time(0));
            return true;
        }
        catch (tf2::TransformException &ex)
        {
            ROS_ERROR("[getTransform] Error: %s", ex.what());
            return false;
        }
    }

    bool isValidPose(const geometry_msgs::PoseWithCovarianceStamped &pose)
    {
        const auto &p = pose.pose.pose.position;
        const auto &o = pose.pose.pose.orientation;
        if (std::isnan(p.x) || std::isnan(p.y) || std::isnan(p.z) ||
            std::isnan(o.x) || std::isnan(o.y) || std::isnan(o.z) || std::isnan(o.w))
        {
            ROS_WARN("[isValidPose] Invalid pose: NaN detected");
            return false;
        }
        if (pose.header.frame_id.empty())
        {
            ROS_WARN("[isValidPose] Invalid pose: empty frame_id");
            return false;
        }
        for (size_t i = 0; i < 6; ++i)
        {
            if (pose.pose.covariance[i * 6 + i] <= 0.0)
            {
                ROS_WARN("[isValidPose] Invalid covariance at index %zu: %.2f", i, pose.pose.covariance[i * 6 + i]);
                return false;
            }
        }
        return true;
    }

    static void push_debug_markers(
        visualization_msgs::MarkerArray &marker_array, const ros::Time &stamp,
        const std::string &frame_id, const Particle &particle, int64_t index)
    {
        visualization_msgs::Marker marker;
        marker.header.frame_id = frame_id;
        marker.header.stamp = stamp;
        marker.ns = "monte_particles";
        marker.id = index;
        marker.type = visualization_msgs::Marker::ARROW;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose = particle.result_pose;
        marker.scale.x = 0.5;
        marker.scale.y = 0.1;
        marker.scale.z = 0.1;
        marker.color.a = 1.0;
        marker.color.r = 1.0;
        marker.color.g = 0.0;
        marker.color.b = 0.0;
        marker_array.markers.push_back(marker);
    }

    static void publish_point_cloud(
        const ros::Time &stamp, const std::string &frame_id,
        const pcl::PointCloud<PointT>::Ptr &cloud, ros::Publisher &pub)
    {
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(*cloud, msg);
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id;
        pub.publish(msg);
    }

    std::tuple<geometry_msgs::PoseWithCovarianceStamped, double> alignUsingMonteCarloTPE(
        std::shared_ptr<pclomp::NormalDistributionsTransform<PointT, PointT>> &ndt_ptr,
        const geometry_msgs::PoseWithCovarianceStamped &initial_pose_with_cov,
        const Parameters &params, ros::Publisher &marker_pub, ros::Publisher &point_cloud_pub)
    {
        ROS_INFO("[MonteCarlo]+++++++Start MonteCarlo++++++");
        auto start_time = std::chrono::high_resolution_clock::now();

        if (!ros::ok())
        {
            ROS_WARN("[MonteCarlo] Stopping due to shutdown");
            return std::make_tuple(geometry_msgs::PoseWithCovarianceStamped(), 0.0);
        }

        if (!ndt_ptr->getInputSource() || !ndt_ptr->getInputTarget())
        {
            ROS_ERROR("[MonteCarlo] Invalid NDT input: source or target cloud is null");
            return std::make_tuple(geometry_msgs::PoseWithCovarianceStamped(), 0.0);
        }
        ROS_INFO("[MonteCarlo] Source cloud size: %zu", ndt_ptr->getInputSource()->size());
        ROS_INFO("[MonteCarlo] Target cloud size: %zu", ndt_ptr->getInputTarget()->size());
        ROS_INFO("[MonteCarlo] Source cloud frame: %s", ndt_ptr->getInputSource()->header.frame_id.c_str());
        ROS_INFO("[MonteCarlo] Target cloud frame: %s", ndt_ptr->getInputTarget()->header.frame_id.c_str());

        if (!isValidPose(initial_pose_with_cov))
        {
            ROS_ERROR("[MonteCarlo] Invalid initial pose");
            return std::make_tuple(geometry_msgs::PoseWithCovarianceStamped(), 0.0);
        }
        ROS_INFO("[MonteCarlo] Initial pose: x=%.2f, y=%.2f, z=%.2f, frame_id=%s",
                 initial_pose_with_cov.pose.pose.position.x,
                 initial_pose_with_cov.pose.pose.position.y,
                 initial_pose_with_cov.pose.pose.position.z,
                 initial_pose_with_cov.header.frame_id.c_str());
        // convert quaternion -> roll, pitch, yaw (RPY)
        const auto base_rpy = vehicle::localization::utils::get_rpy(initial_pose_with_cov.pose.pose);
        // calculate standard deviation from matrix covariance
        const double stddev_x = std::sqrt(initial_pose_with_cov.pose.covariance[0]);
        const double stddev_y = std::sqrt(initial_pose_with_cov.pose.covariance[7]);
        const double stddev_z = std::sqrt(initial_pose_with_cov.pose.covariance[14]);
        const double stddev_roll = std::sqrt(initial_pose_with_cov.pose.covariance[21]);
        const double stddev_pitch = std::sqrt(initial_pose_with_cov.pose.covariance[28]);
        std::cout << "stddev_x,stddev_y,stddev_z,stddev_roll,stddev_pitch:" << stddev_x << " " << stddev_y << " " << stddev_z << " " << stddev_roll << " " << stddev_pitch << std::endl;
        // Create a sample mean vector,representing the center of the particle sampling distribution.
        std::vector<double> sample_mean{
            initial_pose_with_cov.pose.pose.position.x,
            initial_pose_with_cov.pose.pose.position.y,
            initial_pose_with_cov.pose.pose.position.z,
            base_rpy.x,
            base_rpy.y,0.0};
        // represents the standard deviation of the sampling distribution
        std::vector<double> sample_stddev{
            stddev_x * 2.0, stddev_y * 2.0, stddev_z * 2.0,
            stddev_roll * 0.1, stddev_pitch * 0.1,0.1};

        ROS_INFO("[MonteCarlo] Sample mean: x=%.2f, y=%.2f, z=%.2f, roll=%.2f, pitch=%.2f, yaw=%.2f",
                 sample_mean[0], sample_mean[1], sample_mean[2], sample_mean[3], sample_mean[4], sample_mean[5]);
        ROS_INFO("[MonteCarlo] Sample stddev: x=%.2f, y=%.2f, z=%.2f, roll=%.2f, pitch=%.2f, yaw=%.2f",
                 sample_stddev[0], sample_stddev[1], sample_stddev[2], sample_stddev[3], sample_stddev[4], sample_stddev[5]);

        vehicle::localization::utils::TreeStructuredParzenEstimator tpe(
            vehicle::localization::utils::TreeStructuredParzenEstimator::Direction::MAXIMIZE,
            params.initial_pose_estimation.n_startup_trials, sample_mean, sample_stddev);

        std::vector<Particle> particle_array;
        pcl::PointCloud<PointT>::Ptr output_cloud(new pcl::PointCloud<PointT>);
        visualization_msgs::MarkerArray marker_array;
        constexpr int64_t publish_num = 20;
        const int64_t publish_interval = params.initial_pose_estimation.particles_num / publish_num;

        for (int64_t i = 0; i < params.initial_pose_estimation.particles_num; ++i)
        {
            if (!ros::ok())
            {
                ROS_WARN("[MonteCarloTPE] Stopping due to shutdown");
                return std::make_tuple(geometry_msgs::PoseWithCovarianceStamped(), 0.0);
            }

            auto input = tpe.get_next_input();
            geometry_msgs::Pose initial_pose;
            initial_pose.position.x = input[0];
            initial_pose.position.y = input[1];
            initial_pose.position.z = input[2];
            tf2::Quaternion tf_quaternion;
            tf_quaternion.setRPY(input[3], input[4], input[5]);
            initial_pose.orientation = tf2::toMsg(tf_quaternion);
            ROS_INFO("[MonteCarloTPE] Particle %ld initial: x=%.2f, y=%.2f, z=%.2f, roll=%.2f, pitch=%.2f, yaw=%.2f",
                     i, initial_pose.position.x, initial_pose.position.y, initial_pose.position.z,
                     input[3], input[4], input[5]);

            // Align Ndt
            Eigen::Matrix4f initial_pose_matrix = vehicle::localization::utils::pose_to_matrix4f(initial_pose);
            ROS_INFO("[MonteCarloTPE] Particle %ld initial_pose_matrix:", i);
            ROS_INFO("[%.2f %.2f %.2f %.2f]", initial_pose_matrix(0, 0), initial_pose_matrix(0, 1), initial_pose_matrix(0, 2), initial_pose_matrix(0, 3));
            ROS_INFO("[%.2f %.2f %.2f %.2f]", initial_pose_matrix(1, 0), initial_pose_matrix(1, 1), initial_pose_matrix(1, 2), initial_pose_matrix(1, 3));
            ROS_INFO("[%.2f %.2f %.2f %.2f]", initial_pose_matrix(2, 0), initial_pose_matrix(2, 1), initial_pose_matrix(2, 2), initial_pose_matrix(2, 3));
            ROS_INFO("[%.2f %.2f %.2f %.2f]", initial_pose_matrix(3, 0), initial_pose_matrix(3, 1), initial_pose_matrix(3, 2), initial_pose_matrix(3, 3));
            ndt_ptr->align(*output_cloud, initial_pose_matrix);

            Eigen::Matrix4f result_pose_matrix = ndt_ptr->getFinalTransformation();
            geometry_msgs::Pose result_pose = vehicle::localization::utils::matrix4f_to_pose(result_pose_matrix);
            double fitness_score = ndt_ptr->getFitnessScore();
            double transform_probability = ndt_ptr->getTransformationProbability();
            int iteration_num = ndt_ptr->hasConverged() ? ndt_ptr->getFinalNumIteration() : 0;
            ROS_INFO("[MonteCarloTPE] Particle %ld: fitness_score=%.2f, transform_probability=%.2f, iteration_num=%d",
                     i, fitness_score, transform_probability, iteration_num);
            ROS_INFO("[MonteCarloTPE] Particle %ld result: x=%.2f, y=%.2f, z=%.2f",
                     i, result_pose.position.x, result_pose.position.y, result_pose.position.z);

            Particle particle(initial_pose, result_pose, transform_probability, iteration_num);
            particle_array.push_back(particle);

            push_debug_markers(marker_array, ros::Time::now(), params.frame.map_frame, particle, i);
            if ((i + 1) % publish_interval == 0 || (i + 1) == params.initial_pose_estimation.particles_num)
            {
                marker_pub.publish(marker_array);
                marker_array.markers.clear();
            }
            // update TPE to get sample
            auto rpy = vehicle::localization::utils::get_rpy(result_pose);
            vehicle::localization::utils::TreeStructuredParzenEstimator::Input result(6);
            result[0] = result_pose.position.x;
            result[1] = result_pose.position.y;
            result[2] = result_pose.position.z;
            result[3] = rpy.x;
            result[4] = rpy.y;
            result[5] = rpy.z;
            tpe.add_trial({result, transform_probability});
            // publish point align
            pcl::PointCloud<PointT>::Ptr sensor_points_in_map(new pcl::PointCloud<PointT>);
            pcl::transformPointCloud(*ndt_ptr->getInputSource(), *sensor_points_in_map, result_pose_matrix);
            publish_point_cloud(
                initial_pose_with_cov.header.stamp, params.frame.map_frame, sensor_points_in_map, point_cloud_pub);
        }

        if (particle_array.empty())
        {
            ROS_ERROR("[MonteCarloTPE] No particles generated");
            return std::make_tuple(geometry_msgs::PoseWithCovarianceStamped(), 0.0);
        }
        ROS_INFO("[MonteCarloTPE] Total particles: %zu", particle_array.size());

        auto best_particle_ptr = std::max_element(
            particle_array.begin(), particle_array.end(),
            [](const Particle &lhs, const Particle &rhs)
            { return lhs.score < rhs.score; });

        geometry_msgs::PoseWithCovarianceStamped result_pose_with_cov_msg;
        result_pose_with_cov_msg.header.stamp = initial_pose_with_cov.header.stamp;
        result_pose_with_cov_msg.header.frame_id = params.frame.map_frame;

        if (best_particle_ptr == particle_array.end())
        {
            ROS_WARN("[MonteCarloTPE] No valid particle found");
            return std::make_tuple(geometry_msgs::PoseWithCovarianceStamped(), 0.0);
        }

        result_pose_with_cov_msg.pose.pose = best_particle_ptr->result_pose;
        result_pose_with_cov_msg.pose.covariance = initial_pose_with_cov.pose.covariance;
        ROS_INFO("[MonteCarloTPE] Best particle: score=%.2f, x=%.2f, y=%.2f, z=%.2f",
                 best_particle_ptr->score, best_particle_ptr->result_pose.position.x,
                 best_particle_ptr->result_pose.position.y, best_particle_ptr->result_pose.position.z);

        auto end_time = std::chrono::high_resolution_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        ROS_INFO("[MonteCarloTPE] Completed, elapsed time: %ld ms, best score: %.2f,iteration : %d",
                 elapsed, best_particle_ptr->score,best_particle_ptr->iteration_num);

        return std::make_tuple(result_pose_with_cov_msg, best_particle_ptr->score);
    }

} // namespace vehicle::localization::monte
