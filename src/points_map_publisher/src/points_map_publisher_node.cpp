#include <memory>
#include <stdexcept>
#include <string>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class PointsMapPublisher final : public rclcpp::Node
{
public:
  PointsMapPublisher()
  : Node("points_map_publisher")
  {
    const auto pcd_path = declare_parameter<std::string>("pcd_path", "");
    const auto frame_id = declare_parameter<std::string>("frame_id", "map");
    const auto topic = declare_parameter<std::string>("topic", "/points_map");
    if (pcd_path.empty()) {
      throw std::invalid_argument("Parameter 'pcd_path' must not be empty");
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
    if (pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_path, *cloud) < 0) {
      throw std::runtime_error("Failed to load PCD map: " + pcd_path);
    }

    sensor_msgs::msg::PointCloud2 map_message;
    pcl::toROSMsg(*cloud, map_message);
    map_message.header.frame_id = frame_id;
    map_message.header.stamp = now();

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::QoS(1).reliable().transient_local());
    publisher_->publish(map_message);
    RCLCPP_INFO(
      get_logger(), "Published %zu map points on %s from %s",
      cloud->size(), topic.c_str(), pcd_path.c_str());
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PointsMapPublisher>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("points_map_publisher"), "%s", exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
