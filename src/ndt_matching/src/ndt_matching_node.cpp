#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pclomp/ndt_omp.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2_ros/transform_broadcaster.h>

using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;

CloudT::Ptr finite_points(const CloudT & input)
{
  CloudT::Ptr output(new CloudT);
  output->reserve(input.size());
  for (const auto & point : input) {
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
      output->push_back(point);
    }
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = true;
  return output;
}

class NdtMatching final : public rclcpp::Node
{
public:
  NdtMatching()
  : Node("ndt_matching"),
    ndt_(std::make_shared<pclomp::NormalDistributionsTransform<PointT, PointT>>()),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    const auto map_path = declare_parameter<std::string>("map_pcd", "");
    const auto lidar_topic = declare_parameter<std::string>("lidar_topic", "/velodyne_points");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/ndt_pose");
    const auto path_topic = declare_parameter<std::string>("path_topic", "/ndt_path");
    max_path_poses_ = declare_parameter<int>("max_path_poses", 5000);
    const auto aligned_topic =
      declare_parameter<std::string>("aligned_points_topic", "/ndt_aligned_points");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    initial_x_ = declare_parameter<double>("initial_x", 0.0);
    initial_y_ = declare_parameter<double>("initial_y", 0.0);
    initial_z_ = declare_parameter<double>("initial_z", 0.0);
    initial_roll_ = declare_parameter<double>("initial_roll", 0.0);
    initial_pitch_ = declare_parameter<double>("initial_pitch", 0.0);
    initial_yaw_ = declare_parameter<double>("initial_yaw", 0.0);
    map_leaf_size_ = declare_parameter<double>("map_leaf_size", 1.0);
    map_crop_size_ = declare_parameter<double>("map_crop_size", 200.0);
    scan_leaf_size_ = declare_parameter<double>("scan_leaf_size", 2.0);
    ndt_resolution_ = declare_parameter<double>("ndt_resolution", 2.0);
    max_iterations_ = declare_parameter<int>("max_iterations", 10);
    ndt_num_threads_ = declare_parameter<int>("ndt_num_threads", 8);
    ndt_search_method_ = declare_parameter<std::string>("ndt_search_method", "DIRECT7");
    transformation_epsilon_ = declare_parameter<double>("transformation_epsilon", 0.01);
    step_size_ = declare_parameter<double>("step_size", 1.0);
    if (map_path.empty()) {
      throw std::invalid_argument("Parameter 'map_pcd' must not be empty");
    }
    if (!std::isfinite(initial_x_) || !std::isfinite(initial_y_) ||
      !std::isfinite(initial_z_) || !std::isfinite(initial_roll_) ||
      !std::isfinite(initial_pitch_) || !std::isfinite(initial_yaw_))
    {
      throw std::invalid_argument("Initial pose parameters must be finite");
    }
    if (!std::isfinite(map_leaf_size_) || !std::isfinite(scan_leaf_size_) ||
      !std::isfinite(ndt_resolution_) || !std::isfinite(transformation_epsilon_) ||
      !std::isfinite(step_size_) || !std::isfinite(map_crop_size_) ||
      map_leaf_size_ <= 0.0 || map_crop_size_ <= 0.0 ||
      scan_leaf_size_ <= 0.0 || ndt_resolution_ <= 0.0 ||
      transformation_epsilon_ <= 0.0 || step_size_ <= 0.0)
    {
      throw std::invalid_argument(
              "Voxel sizes, NDT resolution, transformation epsilon, and step size "
              "must be finite and positive");
    }
    if (map_leaf_size_ >= ndt_resolution_) {
      throw std::invalid_argument(
              "'map_leaf_size' must be smaller than 'ndt_resolution' to retain enough "
              "points in each NDT covariance voxel");
    }
    if (max_iterations_ <= 0) {
      throw std::invalid_argument("'max_iterations' must be positive");
    }
    if (ndt_num_threads_ <= 0) {
      throw std::invalid_argument("'ndt_num_threads' must be positive");
    }
    if (max_path_poses_ <= 1) {
      throw std::invalid_argument("'max_path_poses' must be greater than one");
    }
    if (ndt_search_method_ != "KDTREE" && ndt_search_method_ != "DIRECT26" &&
      ndt_search_method_ != "DIRECT7" && ndt_search_method_ != "DIRECT1")
    {
      throw std::invalid_argument(
              "'ndt_search_method' must be KDTREE, DIRECT26, DIRECT7, or DIRECT1");
    }

    CloudT::Ptr loaded_map(new CloudT);
    if (pcl::io::loadPCDFile<PointT>(map_path, *loaded_map) < 0) {
      throw std::runtime_error("Failed to load NDT map: " + map_path);
    }
    loaded_map = finite_points(*loaded_map);
    if (loaded_map->empty()) {
      throw std::runtime_error("The NDT map contains no finite XYZ points: " + map_path);
    }
    map_cloud_.reset(new CloudT);
    pcl::VoxelGrid<PointT> map_filter;
    map_filter.setInputCloud(loaded_map);
    map_filter.setLeafSize(
      static_cast<float>(map_leaf_size_),
      static_cast<float>(map_leaf_size_),
      static_cast<float>(map_leaf_size_));
    map_filter.filter(*map_cloud_);
    if (map_cloud_->empty()) {
      throw std::runtime_error("The filtered NDT map is empty");
    }

    ndt_->setTransformationEpsilon(transformation_epsilon_);
    ndt_->setStepSize(step_size_);
    ndt_->setResolution(static_cast<float>(ndt_resolution_));
    ndt_->setMaximumIterations(max_iterations_);
    ndt_->setNumThreads(ndt_num_threads_);
    if (ndt_search_method_ == "KDTREE") {
      ndt_->setNeighborhoodSearchMethod(pclomp::KDTREE);
    } else if (ndt_search_method_ == "DIRECT26") {
      ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT26);
    } else if (ndt_search_method_ == "DIRECT1") {
      ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT1);
    } else {
      ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    }
    const Eigen::Matrix4f initial_transform = make_initial_transform();
    update_local_map(initial_transform.block<3, 1>(0, 3));

    pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      pose_topic, rclcpp::QoS(10));
    path_publisher_ = create_publisher<nav_msgs::msg::Path>(path_topic, rclcpp::QoS(10));
    aligned_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      aligned_topic, rclcpp::SensorDataQoS());
    const auto lidar_qos = rclcpp::SensorDataQoS().keep_last(1);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic,
      lidar_qos,
      std::bind(&NdtMatching::cloud_callback, this, std::placeholders::_1));

    last_transform_ = make_initial_transform();
    has_estimate_ = false;
    RCLCPP_INFO(
      get_logger(),
      "Loaded NDT map with %zu points (%zu after filtering, %zu in local NDT map); "
      "listening on %s",
      loaded_map->size(), map_cloud_->size(), target_map_->size(), lidar_topic.c_str());
  }

private:
  Eigen::Matrix4f make_initial_transform() const
  {
    const Eigen::AngleAxisf roll(
      static_cast<float>(initial_roll_), Eigen::Vector3f::UnitX());
    const Eigen::AngleAxisf pitch(
      static_cast<float>(initial_pitch_), Eigen::Vector3f::UnitY());
    const Eigen::AngleAxisf yaw(
      static_cast<float>(initial_yaw_), Eigen::Vector3f::UnitZ());
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = (yaw * pitch * roll).toRotationMatrix();
    transform(0, 3) = static_cast<float>(initial_x_);
    transform(1, 3) = static_cast<float>(initial_y_);
    transform(2, 3) = static_cast<float>(initial_z_);
    return transform;
  }

  Eigen::Matrix4f make_prediction(int64_t stamp_ns) const
  {
    if (!has_estimate_ || previous_pose_stamp_ns_ <= 0 ||
      last_pose_stamp_ns_ <= previous_pose_stamp_ns_ || stamp_ns <= last_pose_stamp_ns_)
    {
      return has_estimate_ ? last_transform_ : make_initial_transform();
    }

    const int64_t elapsed_ns = stamp_ns - last_pose_stamp_ns_;
    if (elapsed_ns > 1000000000LL) {
      return last_transform_;
    }
    const float ratio = std::clamp(
      static_cast<float>(elapsed_ns) /
      static_cast<float>(last_pose_stamp_ns_ - previous_pose_stamp_ns_), 0.0F, 3.0F);

    Eigen::Matrix4f prediction = last_transform_;
    const Eigen::Vector3f last_position = last_transform_.block<3, 1>(0, 3);
    const Eigen::Vector3f previous_position = previous_transform_.block<3, 1>(0, 3);
    prediction.block<3, 1>(0, 3) = last_position + (last_position - previous_position) * ratio;

    const Eigen::Quaternionf previous_rotation(previous_transform_.block<3, 3>(0, 0));
    const Eigen::Quaternionf last_rotation(last_transform_.block<3, 3>(0, 0));
    const Eigen::Quaternionf delta_rotation = last_rotation * previous_rotation.conjugate();
    const Eigen::AngleAxisf delta_angle(delta_rotation);
    const Eigen::Quaternionf extrapolated_rotation(
      Eigen::AngleAxisf(delta_angle.angle() * ratio, delta_angle.axis()));
    prediction.block<3, 3>(0, 0) = (extrapolated_rotation * last_rotation).toRotationMatrix();
    return prediction;
  }

  void update_local_map(const Eigen::Vector3f & center)
  {
    const float half_size = static_cast<float>(map_crop_size_ * 0.5);
    pcl::CropBox<PointT> crop;
    crop.setInputCloud(map_cloud_);
    crop.setMin(Eigen::Vector4f(
        center.x() - half_size, center.y() - half_size, center.z() - half_size, 1.0F));
    crop.setMax(Eigen::Vector4f(
        center.x() + half_size, center.y() + half_size, center.z() + half_size, 1.0F));
    CloudT::Ptr local_map(new CloudT);
    crop.filter(*local_map);
    if (local_map->empty()) {
      throw std::runtime_error("No map points found in the local NDT map crop");
    }

    target_map_.swap(local_map);
    ndt_->setInputTarget(target_map_);
    local_map_center_ = center;
    RCLCPP_INFO(
      get_logger(), "Updated local NDT map: %zu points centered at (%.1f, %.1f, %.1f)",
      target_map_->size(), center.x(), center.y(), center.z());
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    CloudT::Ptr converted_scan(new CloudT);
    pcl::fromROSMsg(*message, *converted_scan);
    CloudT::Ptr scan = finite_points(*converted_scan);
    if (scan->empty()) {
      RCLCPP_WARN(get_logger(), "Received an empty LiDAR cloud; skipping NDT");
      return;
    }

    CloudT::Ptr filtered_scan(new CloudT);
    pcl::VoxelGrid<PointT> scan_filter;
    scan_filter.setInputCloud(scan);
    scan_filter.setLeafSize(
      static_cast<float>(scan_leaf_size_),
      static_cast<float>(scan_leaf_size_),
      static_cast<float>(scan_leaf_size_));
    scan_filter.filter(*filtered_scan);
    if (filtered_scan->empty()) {
      RCLCPP_WARN(get_logger(), "LiDAR cloud became empty after voxel filtering");
      return;
    }

    ndt_->setInputSource(filtered_scan);
    CloudT aligned;
    const auto stamp_ns =
      static_cast<int64_t>(message->header.stamp.sec) * 1000000000LL +
      message->header.stamp.nanosec;
    Eigen::Matrix4f initial_guess = make_prediction(stamp_ns);
    const Eigen::Vector3f predicted_position = initial_guess.block<3, 1>(0, 3);
    if ((predicted_position - local_map_center_).norm() > map_crop_size_ * 0.25) {
      update_local_map(predicted_position);
    }
    const auto alignment_start = std::chrono::steady_clock::now();
    ndt_->align(aligned, initial_guess);
    const double alignment_seconds = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - alignment_start).count();
    if (!ndt_->hasConverged()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "NDT did not converge after %.2f seconds for this LiDAR cloud", alignment_seconds);
      return;
    }

    const Eigen::Matrix4f previous_transform = last_transform_;
    const bool had_estimate = has_estimate_;
    last_transform_ = ndt_->getFinalTransformation();
    has_estimate_ = true;
    if (had_estimate) {
      previous_transform_ = previous_transform;
      previous_pose_stamp_ns_ = last_pose_stamp_ns_;
    }
    last_pose_stamp_ns_ = stamp_ns;
    const double motion = had_estimate ?
      static_cast<double>(
      (last_transform_.block<3, 1>(0, 3) - previous_transform.block<3, 1>(0, 3)).norm()) : 0.0;
    RCLCPP_INFO(
      get_logger(),
      "NDT scan_stamp=%d.%09u pose map=(%.2f, %.2f, %.2f), step=%.2fm, "
      "iterations=%d, probability=%.6f, scan_points=%zu/%zu, alignment=%.2fs",
      message->header.stamp.sec, message->header.stamp.nanosec,
      last_transform_(0, 3), last_transform_(1, 3), last_transform_(2, 3), motion,
      ndt_->getFinalNumIteration(), ndt_->getTransformationProbability(),
      filtered_scan->size(), scan->size(), alignment_seconds);
    publish_pose(last_transform_, message->header);

    sensor_msgs::msg::PointCloud2 aligned_message;
    pcl::transformPointCloud(*scan, aligned, last_transform_);
    pcl::toROSMsg(aligned, aligned_message);
    aligned_message.header.stamp = now();
    aligned_message.header.frame_id = map_frame_;
    aligned_publisher_->publish(aligned_message);
  }

  void publish_pose(
    const Eigen::Matrix4f & transform, const std_msgs::msg::Header & input_header)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = input_header;
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = transform(0, 3);
    pose.pose.position.y = transform(1, 3);
    pose.pose.position.z = transform(2, 3);

    const Eigen::Quaternionf rotation(transform.block<3, 3>(0, 0));
    pose.pose.orientation.x = rotation.x();
    pose.pose.orientation.y = rotation.y();
    pose.pose.orientation.z = rotation.z();
    pose.pose.orientation.w = rotation.w();
    pose_publisher_->publish(pose);

    geometry_msgs::msg::TransformStamped pose_transform;
    pose_transform.header = pose.header;
    pose_transform.child_frame_id = "ndt_lidar";
    pose_transform.transform.translation.x = pose.pose.position.x;
    pose_transform.transform.translation.y = pose.pose.position.y;
    pose_transform.transform.translation.z = pose.pose.position.z;
    pose_transform.transform.rotation = pose.pose.orientation;
    tf_broadcaster_->sendTransform(pose_transform);

    path_.header = pose.header;
    if (path_.poses.size() >= static_cast<std::size_t>(max_path_poses_)) {
      path_.poses.erase(path_.poses.begin());
    }
    path_.poses.push_back(pose);
    path_publisher_->publish(path_);
  }

  std::shared_ptr<pclomp::NormalDistributionsTransform<PointT, PointT>> ndt_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  CloudT::Ptr target_map_;
  CloudT::Ptr map_cloud_;
  Eigen::Vector3f local_map_center_{Eigen::Vector3f::Zero()};
  Eigen::Matrix4f last_transform_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix4f previous_transform_{Eigen::Matrix4f::Identity()};
  bool has_estimate_{false};
  int64_t previous_pose_stamp_ns_{0};
  int64_t last_pose_stamp_ns_{0};
  std::string map_frame_;
  double initial_x_{0.0};
  double initial_y_{0.0};
  double initial_z_{0.0};
  double initial_roll_{0.0};
  double initial_pitch_{0.0};
  double initial_yaw_{0.0};
  double map_leaf_size_{1.0};
  double map_crop_size_{200.0};
  double scan_leaf_size_{2.0};
  double ndt_resolution_{2.0};
  double transformation_epsilon_{0.01};
  double step_size_{1.0};
  int max_iterations_{10};
  int ndt_num_threads_{8};
  std::string ndt_search_method_{"DIRECT7"};
  int max_path_poses_{5000};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_publisher_;
  nav_msgs::msg::Path path_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<NdtMatching>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("ndt_matching"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
