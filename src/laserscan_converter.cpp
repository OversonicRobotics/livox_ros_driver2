#include "laserscan_converter.h"

#include <algorithm>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace livox_ros {

LaserScanConverter::LaserScanConverter(const LaserScanConfig& config,
                                       std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                                       rclcpp::Node* node)
    : config_(config), tf_buffer_(tf_buffer), node_(node) {
  pub_ = node_->create_publisher<LaserScan>(config_.topic, rclcpp::SensorDataQoS());
  RCLCPP_INFO(node_->get_logger(), "LaserScan converter enabled, publishing on '%s'",
              config_.topic.c_str());
}

LaserScan LaserScanConverter::CreateEmptyScan(const std_msgs::msg::Header& header) const {
  LaserScan scan;
  scan.header = header;
  if (!config_.target_frame.empty()) {
    scan.header.frame_id = config_.target_frame;
  }
  scan.angle_min = config_.angle_min;
  scan.angle_max = config_.angle_max;
  scan.angle_increment = config_.angle_increment;
  scan.time_increment = 0.0;
  scan.scan_time = config_.scan_time;
  scan.range_min = config_.range_min;
  scan.range_max = config_.range_max;

  uint32_t ranges_size = std::ceil(
      (scan.angle_max - scan.angle_min) / scan.angle_increment);

  if (config_.use_inf) {
    scan.ranges.assign(ranges_size, std::numeric_limits<float>::infinity());
  } else {
    scan.ranges.assign(ranges_size,
        static_cast<float>(scan.range_max + config_.inf_epsilon));
  }
  return scan;
}

void LaserScanConverter::AccumulateAndPublish(LaserScan& scan) {
  if (config_.buffer_size > 1) {
    const float empty_val = config_.use_inf
        ? std::numeric_limits<float>::infinity()
        : static_cast<float>(config_.range_max + config_.inf_epsilon);

    std::lock_guard<std::mutex> lock(scan_history_mutex_);

    scan_history_.push_back(scan.ranges);
    while (static_cast<int>(scan_history_.size()) > config_.buffer_size) {
      scan_history_.pop_front();
    }

    std::vector<float>& merged = scan.ranges;
    std::fill(merged.begin(), merged.end(), empty_val);
    for (const auto& past : scan_history_) {
      for (size_t i = 0; i < merged.size() && i < past.size(); ++i) {
        if (past[i] < merged[i]) {
          merged[i] = past[i];
        }
      }
    }
  }

  if (config_.interpolation_steps > 0) {
    InterpolateScan(scan);
  }

  pub_->publish(scan);
}

void LaserScanConverter::InterpolateScan(LaserScan& scan) const {
  const int K = config_.interpolation_steps;
  const float empty_val = config_.use_inf
      ? std::numeric_limits<float>::infinity()
      : static_cast<float>(config_.range_max + config_.inf_epsilon);
  const float max_d = static_cast<float>(config_.interpolation_max_distance);

  const size_t orig_size = scan.ranges.size();
  std::vector<float> out;
  out.reserve(orig_size * (K + 1));

  for (size_t i = 0; i < orig_size; ++i) {
    out.push_back(scan.ranges[i]);

    if (K > 0 && i + 1 < orig_size) {
      const float r1 = scan.ranges[i];
      const float r2 = scan.ranges[i + 1];
      const float dtheta = scan.angle_increment;

      const bool r1_valid = std::isfinite(r1) && r1 < scan.range_max;
      const bool r2_valid = std::isfinite(r2) && r2 < scan.range_max;

      bool do_interp = false;
      if (r1_valid && r2_valid) {
        float d = std::sqrt(r1 * r1 + r2 * r2 - 2.0f * r1 * r2 * std::cos(dtheta));
        do_interp = (d <= max_d);
      }

      for (int k = 1; k <= K; ++k) {
        if (do_interp) {
          float t = static_cast<float>(k) / static_cast<float>(K + 1);
          out.push_back(r1 + t * (r2 - r1));
        } else {
          out.push_back(empty_val);
        }
      }
    }
  }

  scan.ranges = std::move(out);
  scan.angle_increment = static_cast<float>(config_.angle_increment) / static_cast<float>(K + 1);
}

void LaserScanConverter::ConvertAndPublish(const PointCloud2& cloud) {
  auto scan = CreateEmptyScan(cloud.header);

  const PointCloud2* cloud_ptr = &cloud;
  PointCloud2 transformed;

  if (!config_.target_frame.empty() &&
      config_.target_frame != cloud.header.frame_id) {
    try {
      tf_buffer_->transform(cloud, transformed, config_.target_frame,
                            tf2::durationFromSec(0.01));
      cloud_ptr = &transformed;
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "LaserScan TF failure: %s", ex.what());
      return;
    }
  }

  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud_ptr, "x"),
       iter_y(*cloud_ptr, "y"), iter_z(*cloud_ptr, "z");
       iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) {
      continue;
    }

    if (*iter_z > config_.max_height || *iter_z < config_.min_height) {
      continue;
    }

    double range = std::hypot(*iter_x, *iter_y);
    if (range < config_.range_min || range > config_.range_max) {
      continue;
    }

    double angle = std::atan2(*iter_y, *iter_x);
    if (angle < scan.angle_min || angle > scan.angle_max) {
      continue;
    }

    int index = static_cast<int>(
        (angle - scan.angle_min) / scan.angle_increment);
    if (index >= 0 && index < static_cast<int>(scan.ranges.size()) &&
        range < scan.ranges[index]) {
      scan.ranges[index] = static_cast<float>(range);
    }
  }

  AccumulateAndPublish(scan);
}

void LaserScanConverter::ConvertAndPublish(const CustomMsg& msg) {
  auto scan = CreateEmptyScan(msg.header);

  tf2::Transform tf_transform;
  tf_transform.setIdentity();

  bool needs_transform = (!config_.target_frame.empty() &&
                          msg.header.frame_id != config_.target_frame);

  if (needs_transform) {
    try {
      geometry_msgs::msg::TransformStamped transform_stamped =
          tf_buffer_->lookupTransform(config_.target_frame,
                                      msg.header.frame_id,
                                      tf2::TimePointZero);
      tf2::fromMsg(transform_stamped.transform, tf_transform);
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "LaserScan TF failure: %s", ex.what());
      return;
    }
  }

  for (const auto& point : msg.points) {
    float x = point.x;
    float y = point.y;
    float z = point.z;

    if (needs_transform) {
      tf2::Vector3 pt(x, y, z);
      tf2::Vector3 pt_transformed = tf_transform * pt;
      x = static_cast<float>(pt_transformed.x());
      y = static_cast<float>(pt_transformed.y());
      z = static_cast<float>(pt_transformed.z());
    }

    if (std::isnan(x) || std::isnan(y) || std::isnan(z)) continue;
    if (z > config_.max_height || z < config_.min_height) continue;

    double range = std::hypot(x, y);
    if (range < config_.range_min || range > config_.range_max) continue;

    double angle = std::atan2(y, x);
    if (angle < scan.angle_min || angle > scan.angle_max) continue;

    int index = static_cast<int>(
        (angle - scan.angle_min) / scan.angle_increment);
    if (index >= 0 && index < static_cast<int>(scan.ranges.size()) &&
        range < scan.ranges[index]) {
      scan.ranges[index] = static_cast<float>(range);
    }
  }

  AccumulateAndPublish(scan);
}

}  // namespace livox_ros
