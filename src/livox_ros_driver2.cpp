//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include <iostream>
#include <chrono>
#include <vector>
#include <csignal>
#include <thread>

#include "include/livox_ros_driver2.h"
#include "include/ros2_headers.h"
#include "driver_node.h"
#include "lddc.h"
#include "lds_lidar.h"
#include "laserscan_converter.h"

#include "oversonic_nav2_msgs/msg/custom_point.hpp"
#include "oversonic_nav2_msgs/msg/custom_msg.hpp"

using namespace livox_ros;

namespace livox_ros
{
DriverNode::DriverNode(const rclcpp::NodeOptions & node_options)
: Node("livox_driver_node", node_options)
{
  DRIVER_INFO(*this, "Livox Ros Driver2 Version: %s", LIVOX_ROS_DRIVER2_VERSION_STRING);

  /** Init default system parameter */
  int xfer_format = kPointCloud2Msg;
  int multi_topic = 0;
  int data_src = kSourceRawLidar;
  double publish_freq = 10.0; /* Hz */
  int output_type = kOutputToRos;
  std::string frame_id;
  bool merge_pointcloud = false;

  this->declare_parameter("xfer_format", xfer_format);
  this->declare_parameter("multi_topic", 0);
  this->declare_parameter("data_src", data_src);
  this->declare_parameter("publish_freq", 10.0);
  this->declare_parameter("output_data_type", output_type);
  this->declare_parameter("frame_id", "frame_default");
  this->declare_parameter("user_config_path", "path_default");
  this->declare_parameter("merge_pointcloud", false);

  this->get_parameter("xfer_format", xfer_format);
  this->get_parameter("multi_topic", multi_topic);
  this->get_parameter("data_src", data_src);
  this->get_parameter("publish_freq", publish_freq);
  this->get_parameter("output_data_type", output_type);
  this->get_parameter("frame_id", frame_id);
  this->get_parameter("merge_pointcloud", merge_pointcloud);

  bool laserscan_enabled = false;
  this->declare_parameter("laserscan_enabled", false);
  this->get_parameter("laserscan_enabled", laserscan_enabled);

  std::string laserscan_target_frame;
  this->declare_parameter("laserscan_target_frame", std::string(""));
  this->get_parameter("laserscan_target_frame", laserscan_target_frame);

  std::string laserscan_topic;
  this->declare_parameter("laserscan_topic", std::string("laserscan"));
  this->get_parameter("laserscan_topic", laserscan_topic);

  double laserscan_min_height, laserscan_max_height;
  this->declare_parameter("laserscan_min_height", -1.0);
  this->declare_parameter("laserscan_max_height", 2.0);
  this->get_parameter("laserscan_min_height", laserscan_min_height);
  this->get_parameter("laserscan_max_height", laserscan_max_height);

  double laserscan_angle_min, laserscan_angle_max, laserscan_angle_increment;
  this->declare_parameter("laserscan_angle_min", -M_PI);
  this->declare_parameter("laserscan_angle_max", M_PI);
  this->declare_parameter("laserscan_angle_increment", M_PI / 180.0);
  this->get_parameter("laserscan_angle_min", laserscan_angle_min);
  this->get_parameter("laserscan_angle_max", laserscan_angle_max);
  this->get_parameter("laserscan_angle_increment", laserscan_angle_increment);

  double laserscan_range_min, laserscan_range_max;
  this->declare_parameter("laserscan_range_min", 0.0);
  this->declare_parameter("laserscan_range_max", 100.0);
  this->get_parameter("laserscan_range_min", laserscan_range_min);
  this->get_parameter("laserscan_range_max", laserscan_range_max);

  double laserscan_scan_time;
  this->declare_parameter("laserscan_scan_time", 0.1);
  this->get_parameter("laserscan_scan_time", laserscan_scan_time);

  bool laserscan_use_inf;
  this->declare_parameter("laserscan_use_inf", true);
  this->get_parameter("laserscan_use_inf", laserscan_use_inf);

  double laserscan_inf_epsilon;
  this->declare_parameter("laserscan_inf_epsilon", 1.0);
  this->get_parameter("laserscan_inf_epsilon", laserscan_inf_epsilon);

  int laserscan_buffer_size;
  this->declare_parameter("laserscan_buffer_size", 1);
  this->get_parameter("laserscan_buffer_size", laserscan_buffer_size);

  int laserscan_interpolation_steps;
  this->declare_parameter("laserscan_interpolation_steps", 0);
  this->get_parameter("laserscan_interpolation_steps", laserscan_interpolation_steps);

  double laserscan_interpolation_max_distance;
  this->declare_parameter("laserscan_interpolation_max_distance", 0.1);
  this->get_parameter("laserscan_interpolation_max_distance", laserscan_interpolation_max_distance);

  publish_freq = std::clamp(publish_freq, 0.5, 100.0);

  future_ = exit_signal_.get_future();

  /** Lidar data distribute control and lidar data source set */
  lddc_ptr_ = std::make_unique<Lddc>(xfer_format, multi_topic, data_src, output_type, publish_freq, frame_id, merge_pointcloud);
  lddc_ptr_->SetRosNode(this);

  if (laserscan_enabled) {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    LaserScanConfig ls_config;
    ls_config.enabled = true;
    ls_config.target_frame = laserscan_target_frame;
    ls_config.topic = laserscan_topic;
    ls_config.min_height = laserscan_min_height;
    ls_config.max_height = laserscan_max_height;
    ls_config.angle_min = laserscan_angle_min;
    ls_config.angle_max = laserscan_angle_max;
    ls_config.angle_increment = laserscan_angle_increment;
    ls_config.range_min = laserscan_range_min;
    ls_config.range_max = laserscan_range_max;
    ls_config.scan_time = laserscan_scan_time;
    ls_config.use_inf = laserscan_use_inf;
    ls_config.inf_epsilon = laserscan_inf_epsilon;
    ls_config.buffer_size = laserscan_buffer_size;
    ls_config.interpolation_steps = laserscan_interpolation_steps;
    ls_config.interpolation_max_distance = laserscan_interpolation_max_distance;

    lddc_ptr_->SetLaserScanConfig(ls_config, tf_buffer_, this);

    DRIVER_INFO(*this, "LaserScan conversion enabled, target_frame='%s'",
                laserscan_target_frame.c_str());
  }

  if (data_src == kSourceRawLidar) {
    DRIVER_INFO(*this, "Data Source is raw lidar.");

    std::string user_config_path;
    this->get_parameter("user_config_path", user_config_path);
    DRIVER_INFO(*this, "Config file : %s", user_config_path.c_str());

    LdsLidar *read_lidar = LdsLidar::GetInstance(publish_freq);
    lddc_ptr_->RegisterLds(static_cast<Lds *>(read_lidar));

    if ((read_lidar->InitLdsLidar(user_config_path))) {
      DRIVER_INFO(*this, "Init lds lidar success!");
    } else {
      DRIVER_ERROR(*this, "Init lds lidar fail!");
    }
  } else {
    DRIVER_ERROR(*this, "Invalid data src (%d), please check the launch file", data_src);
  }

  pointclouddata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::PointCloudDataPollThread, this);
  imudata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::ImuDataPollThread, this);
}

}  // namespace livox_ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(livox_ros::DriverNode)

void DriverNode::PointCloudDataPollThread()
{
  std::future_status status;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  do {
    lddc_ptr_->DistributePointCloudData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

void DriverNode::ImuDataPollThread()
{
  std::future_status status;
  std::this_thread::sleep_for(std::chrono::seconds(3));
  do {
    lddc_ptr_->DistributeImuData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}
