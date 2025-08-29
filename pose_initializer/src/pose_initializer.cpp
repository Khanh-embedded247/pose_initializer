#include "pose_initializer/pose_initializer.h"
#include "basic_process_operations/func_base.h"   

Pose_Initializer::Pose_Initializer(ros::NodeHandle nh, ros::NodeHandle private_nh)
    : nh_(nh),
      private_nh_(private_nh),
      object_pre_(new pclomp::NormalDistributionsTransform<PointT, PointT>()),
      transformed_cloud_(new pcl::PointCloud<PointT>()),
      cloud_target_(new pcl::PointCloud<PointT>()),
      map_frame_("enu"),
      tfListener(tfBuffer)
{
    object_pre_->setResolution(2.0);
    object_pre_->setStepSize(0.1);
    object_pre_->setTransformationEpsilon(0.01);
    object_pre_->setMaximumIterations(30);
    object_pre_->setNumThreads(4);

    setupPublishers();
    setupSubscribers();
    setupServices();

    private_nh_.param<float>("filter_point_lidar", filter_point_, 3.0);
    private_nh_.param<int>("particles_num", temp_particles_num_, 500);
    private_nh_.param<int>("n_startup_trials", temp_n_startup_trials_, 50);

    params_.initial_pose_estimation.particles_num   = temp_particles_num_;
    params_.initial_pose_estimation.n_startup_trials = temp_n_startup_trials_;
    params_.frame.map_frame = map_frame_;
}

Pose_Initializer::~Pose_Initializer() = default;

void Pose_Initializer::setupPublishers() {
    points_monte_aligned_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/aligned_points_monte", 5);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("monte_markers", 1);
    init_monte_ = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose", 1);
}

void Pose_Initializer::setupSubscribers() {
    points_source_sub_ = nh_.subscribe("velodyne_points", 5, &Pose_Initializer::points_source_callback, this);
    points_target_sub_ = nh_.subscribe("/map_enu", 1, &Pose_Initializer::point_target_callback, this);
}

void Pose_Initializer::setupServices() {
    first_point_server_ = nh_.advertiseService("monte_align_srv", &Pose_Initializer::serviceInit, this);
}

void Pose_Initializer::point_target_callback(const sensor_msgs::PointCloud2ConstPtr &points_msg) {
    if (map_loaded_) return;

    std::lock_guard<std::mutex> lock(monte_init_);
    pcl::fromROSMsg(*points_msg, *cloud_target_);
    cloud_target_->header.frame_id = map_frame_;
    object_pre_->setInputTarget(cloud_target_);
    map_loaded_.store(true);
    ROS_INFO("Map loaded and set as NDT target.");
}

void Pose_Initializer::points_source_callback(const sensor_msgs::PointCloud2ConstPtr &points_msg) {
    pcl::PointCloud<PointT>::Ptr pcl_cloud(new pcl::PointCloud<PointT>());
    pcl::fromROSMsg(*points_msg, *pcl_cloud);

    if (pcl_cloud->empty()) {
        ROS_WARN("Received empty LiDAR cloud.");
        return;
    }

    auto filtered = vehicle::localization::utils::voxelGridFilter<PointT>(pcl_cloud, filter_point_);
    if (!filtered) return;

    std::lock_guard<std::mutex> lock(monte_init_);

    try {
        geometry_msgs::TransformStamped transform_stamped =
            tfBuffer.lookupTransform("base_link", points_msg->header.frame_id, ros::Time(0));

        Eigen::Isometry3d iso = tf2::transformToEigen(transform_stamped.transform);
        Eigen::Matrix4f tf = iso.matrix().cast<float>();

        pcl::transformPointCloud(*filtered, *transformed_cloud_, tf);
        transformed_cloud_->header.frame_id = "base_link";
        object_pre_->setInputSource(transformed_cloud_);
    }
    catch (tf2::TransformException &ex) {
        ROS_WARN("Transform lookup failed: %s", ex.what());
        object_pre_->setInputSource(filtered);
    }
}

bool Pose_Initializer::serviceInit(vehicle_localization_util::PoseWithCovarianceStamped::Request &req,
                                   vehicle_localization_util::PoseWithCovarianceStamped::Response &res) {
    std::lock_guard<std::mutex> lock(monte_init_);
    ROS_INFO("[serviceInit] Received initial pose request.");

    geometry_msgs::TransformStamped transform;
    if (!vehicle::localization::utils::getTransform(tfBuffer, req.pose_with_cov.header.frame_id, map_frame_, transform)) {
        ROS_ERROR("[serviceInit] Failed to get transform from %s to %s",
                  req.pose_with_cov.header.frame_id.c_str(), map_frame_.c_str());
        return false;
    }

    geometry_msgs::PoseWithCovarianceStamped map_tf_initial_pose;
    tf2::doTransform(req.pose_with_cov, map_tf_initial_pose, transform);
    map_tf_initial_pose.header.frame_id = map_frame_;

    auto [pose_with_cov, score] =
        vehicle::localization::monte::alignUsingMonteCarloTPE(object_pre_, map_tf_initial_pose,
                                                              params_, marker_pub_, points_monte_aligned_pub_);

    if (!vehicle::localization::utils::isValidPose(pose_with_cov)) {
        ROS_ERROR("[serviceInit] Monte Carlo failed: invalid pose.");
        return false;
    }

    if (score > 4.0) {
        init_monte_.publish(pose_with_cov);
        res.pose_with_cov = pose_with_cov;
        return true;
    }
    return false;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "pose_initializer");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    Pose_Initializer pose_initializer(nh, private_nh);
    ROS_INFO("Pose_Initializer node started.");
    ros::spin();
    return 0;
}
