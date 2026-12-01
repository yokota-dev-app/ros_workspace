#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include <Eigen/Core>
#include <pcl/ModelCoefficients.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using InputPoint = pcl::PointXYZI;
using InputCloud = pcl::PointCloud<InputPoint>;
using ColoredPoint = pcl::PointXYZRGB;
using ColoredCloud = pcl::PointCloud<ColoredPoint>;

struct GridKey
{
  std::int64_t x;
  std::int64_t y;

  bool operator<(const GridKey & other) const
  {
    return std::tie(x, y) < std::tie(other.x, other.y);
  }
};

struct GridHeight
{
  double minimum;
  double maximum;
  std::size_t count;
};

class TraversabilityDetection final : public rclcpp::Node
{
public:
  TraversabilityDetection()
  : Node("traversability_detection")
  {
    const auto input_topic =
      declare_parameter<std::string>("input_topic", "/velodyne_points");
    const auto drivable_topic =
      declare_parameter<std::string>("drivable_topic", "/traversability/drivable_points");
    const auto obstacle_topic =
      declare_parameter<std::string>("obstacle_topic", "/traversability/obstacle_points");
    const auto unknown_topic =
      declare_parameter<std::string>("unknown_topic", "/traversability/unknown_points");
    grid_size_ = declare_parameter<double>("grid_size", 0.5);
    obstacle_height_threshold_ =
      declare_parameter<double>("obstacle_height_threshold", 0.25);
    min_points_per_cell_ = declare_parameter<int>("min_points_per_cell", 5);
    use_ground_ransac_ = declare_parameter<bool>("use_ground_ransac", true);
    ground_distance_threshold_ =
      declare_parameter<double>("ground_distance_threshold", 0.15);
    ground_angle_tolerance_ =
      declare_parameter<double>("ground_angle_tolerance", 20.0);
    ransac_max_iterations_ = declare_parameter<int>("ransac_max_iterations", 100);
    ransac_min_inliers_ = declare_parameter<int>("ransac_min_inliers", 50);

    if (!std::isfinite(grid_size_) || grid_size_ <= 0.0 ||
      !std::isfinite(obstacle_height_threshold_) || obstacle_height_threshold_ <= 0.0 ||
      !std::isfinite(ground_distance_threshold_) || ground_distance_threshold_ <= 0.0 ||
      !std::isfinite(ground_angle_tolerance_) || ground_angle_tolerance_ <= 0.0 ||
      ground_angle_tolerance_ >= 90.0 || min_points_per_cell_ <= 0 ||
      ransac_max_iterations_ <= 0 || ransac_min_inliers_ < 3)
    {
      throw std::invalid_argument("Invalid traversability or RANSAC parameter values");
    }

    drivable_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(drivable_topic, rclcpp::SensorDataQoS());
    obstacle_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(obstacle_topic, rclcpp::SensorDataQoS());
    unknown_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(unknown_topic, rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&TraversabilityDetection::on_cloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Subscribing to %s; publishing drivable, obstacle, and unknown points to %s, %s, and %s",
      input_topic.c_str(), drivable_topic.c_str(), obstacle_topic.c_str(), unknown_topic.c_str());
  }

private:
  bool estimate_ground(
    const InputCloud::ConstPtr & cloud, Eigen::Vector4f & coefficients) const
  {
    if (!use_ground_ransac_) {
      return false;
    }

    pcl::SACSegmentation<InputPoint> segmentation;
    segmentation.setOptimizeCoefficients(true);
    segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    segmentation.setMethodType(pcl::SAC_RANSAC);
    segmentation.setAxis(Eigen::Vector3f::UnitZ());
    segmentation.setEpsAngle(
      ground_angle_tolerance_ * std::acos(-1.0) / 180.0);
    segmentation.setDistanceThreshold(ground_distance_threshold_);
    segmentation.setMaxIterations(ransac_max_iterations_);
    segmentation.setInputCloud(cloud);

    pcl::PointIndices inliers;
    pcl::ModelCoefficients model;
    segmentation.segment(inliers, model);
    if (inliers.indices.size() < static_cast<std::size_t>(ransac_min_inliers_) ||
      model.values.size() != 4)
    {
      return false;
    }

    coefficients << model.values[0], model.values[1], model.values[2], model.values[3];
    const float normal_length = coefficients.head<3>().norm();
    if (!std::isfinite(normal_length) || normal_length <= 0.0F) {
      return false;
    }
    coefficients /= normal_length;
    return true;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr message)
  {
    InputCloud::Ptr input(new InputCloud);
    try {
      pcl::fromROSMsg(*message, *input);
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(get_logger(), "Failed to decode input PointCloud2: %s", exception.what());
      return;
    }

    InputCloud::Ptr cloud(new InputCloud);
    cloud->reserve(input->size());
    for (const auto & point : *input) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        cloud->push_back(point);
      }
    }
    if (cloud->empty()) {
      RCLCPP_WARN(get_logger(), "Input cloud contains no finite XYZ points; skipping scan");
      return;
    }
    cloud->width = static_cast<std::uint32_t>(cloud->size());
    cloud->height = 1;
    cloud->is_dense = true;

    Eigen::Vector4f ground_plane = Eigen::Vector4f::Zero();
    const bool has_ground = estimate_ground(cloud, ground_plane);
    if (use_ground_ransac_ && !has_ground) {
      RCLCPP_WARN(
        get_logger(),
        "RANSAC could not estimate a ground plane; classifying all points as unknown");
    }

    std::map<GridKey, GridHeight> grid;
    for (const auto & point : *cloud) {
      const auto cell_x = static_cast<std::int64_t>(std::floor(point.x / grid_size_));
      const auto cell_y = static_cast<std::int64_t>(std::floor(point.y / grid_size_));
      double height = point.z;
      if (has_ground) {
        height =
          (ground_plane[0] * point.x + ground_plane[1] * point.y +
          ground_plane[2] * point.z + ground_plane[3]);
      }

      const GridKey key{cell_x, cell_y};
      const auto cell = grid.find(key);
      if (cell == grid.end()) {
        grid.emplace(key, GridHeight{height, height, 1});
      } else {
        cell->second.minimum = std::min(cell->second.minimum, height);
        cell->second.maximum = std::max(cell->second.maximum, height);
        ++cell->second.count;
      }
    }

    ColoredCloud::Ptr drivable(new ColoredCloud);
    ColoredCloud::Ptr obstacles(new ColoredCloud);
    ColoredCloud::Ptr unknown(new ColoredCloud);
    drivable->reserve(cloud->size());
    obstacles->reserve(cloud->size());
    unknown->reserve(cloud->size());
    for (const auto & point : *cloud) {
      const GridKey key{
        static_cast<std::int64_t>(std::floor(point.x / grid_size_)),
        static_cast<std::int64_t>(std::floor(point.y / grid_size_))};
      const auto & cell = grid.at(key);
      const double ground_to_max = has_ground ? std::max(0.0, cell.maximum) : 0.0;
      const double ground_to_min = has_ground ? std::min(0.0, cell.minimum) : cell.minimum;
      const bool insufficient_points =
        cell.count < static_cast<std::size_t>(min_points_per_cell_);
      const bool is_unknown = (use_ground_ransac_ && !has_ground) || insufficient_points;
      const bool is_obstacle =
        !is_unknown && (ground_to_max - ground_to_min >= obstacle_height_threshold_);

      ColoredPoint colored;
      colored.x = point.x;
      colored.y = point.y;
      colored.z = point.z;
      if (is_unknown) {
        colored.r = 128;
        colored.g = 128;
        colored.b = 128;
      } else if (is_obstacle) {
        colored.r = 255;
        colored.g = 0;
        colored.b = 0;
      } else {
        colored.r = 0;
        colored.g = 255;
        colored.b = 0;
      }
      colored.a = 255;
      if (is_unknown) {
        unknown->push_back(colored);
      } else if (is_obstacle) {
        obstacles->push_back(colored);
      } else {
        drivable->push_back(colored);
      }
    }

    drivable->width = static_cast<std::uint32_t>(drivable->size());
    drivable->height = 1;
    drivable->is_dense = true;
    obstacles->width = static_cast<std::uint32_t>(obstacles->size());
    obstacles->height = 1;
    obstacles->is_dense = true;
    unknown->width = static_cast<std::uint32_t>(unknown->size());
    unknown->height = 1;
    unknown->is_dense = true;

    sensor_msgs::msg::PointCloud2 drivable_message;
    sensor_msgs::msg::PointCloud2 obstacle_message;
    sensor_msgs::msg::PointCloud2 unknown_message;
    pcl::toROSMsg(*drivable, drivable_message);
    pcl::toROSMsg(*obstacles, obstacle_message);
    pcl::toROSMsg(*unknown, unknown_message);
    drivable_message.header = message->header;
    obstacle_message.header = message->header;
    unknown_message.header = message->header;
    drivable_publisher_->publish(std::move(drivable_message));
    obstacle_publisher_->publish(std::move(obstacle_message));
    unknown_publisher_->publish(std::move(unknown_message));

    RCLCPP_DEBUG(
      get_logger(),
      "Classified %zu points: %zu drivable, %zu obstacles, %zu unknown across %zu cells",
      cloud->size(), drivable->size(), obstacles->size(), unknown->size(), grid.size());
  }

  double grid_size_{0.5};
  double obstacle_height_threshold_{0.25};
  int min_points_per_cell_{5};
  bool use_ground_ransac_{true};
  double ground_distance_threshold_{0.15};
  double ground_angle_tolerance_{20.0};
  int ransac_max_iterations_{100};
  int ransac_min_inliers_{50};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr drivable_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr unknown_publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<TraversabilityDetection>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("traversability_detection"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
