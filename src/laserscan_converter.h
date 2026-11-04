#ifndef LIVOX_ROS_DRIVER2_LASERSCAN_CONVERTER_H_
#define LIVOX_ROS_DRIVER2_LASERSCAN_CONVERTER_H_

#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "include/ros2_headers.h"

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.hpp>

namespace livox_ros {

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using CustomMsg = oversonic_nav2_msgs::msg::CustomMsg;

struct LaserScanConfig {
  bool enabled = false;
  std::string target_frame = "";
  std::string topic = "laserscan";
  double min_height = -1.0;
  double max_height = 2.0;
  double angle_min = -M_PI;
  double angle_max = M_PI;
  double angle_increment = M_PI / 180.0;
  double range_min = 0.0;
  double range_max = 100.0;
  double scan_time = 0.1;
  bool use_inf = true;
  double inf_epsilon = 1.0;
  int buffer_size = 1;
  int interpolation_steps = 0;
  double interpolation_max_distance = 0.1;
};

class LaserScanConverter {
 public:
  LaserScanConverter(const LaserScanConfig& config,
                     std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                     rclcpp::Node* node);

  void ConvertAndPublish(const PointCloud2& cloud);
  void ConvertAndPublish(const CustomMsg& msg);

 private:
  LaserScan CreateEmptyScan(const std_msgs::msg::Header& header) const;
  void AccumulateAndPublish(LaserScan& scan);
  void InterpolateScan(LaserScan& scan) const;

  LaserScanConfig config_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Node* node_;
  std::shared_ptr<rclcpp::Publisher<LaserScan>> pub_;

  std::deque<std::vector<float>> scan_history_;
  std::mutex scan_history_mutex_;
};

}  // namespace livox_ros

#endif  // LIVOX_ROS_DRIVER2_LASERSCAN_CONVERTER_H_
