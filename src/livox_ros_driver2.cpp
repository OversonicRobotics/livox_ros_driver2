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
#include <algorithm>
#include <stdexcept>
#include <csignal>
#include <thread>

#include "include/livox_ros_driver2.h"
#include "include/ros2_headers.h"
#include "driver_node.h"
#include "lddc.h"
#include "lds_lidar.h"
#include "comm/pub_handler.h"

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
  bool merge_pointcloud = false;
  double diagnostic_frequency = 1.0;

  this->declare_parameter("xfer_format", xfer_format);
  this->declare_parameter("multi_topic", 0);
  this->declare_parameter("data_src", data_src);
  this->declare_parameter("publish_freq", 10.0);
  this->declare_parameter("output_data_type", output_type);
  this->declare_parameter("user_config_path", "path_default");
  this->declare_parameter("merge_pointcloud", false);
  this->declare_parameter("diagnostic_frequency", diagnostic_frequency);

  this->get_parameter("xfer_format", xfer_format);
  this->get_parameter("multi_topic", multi_topic);
  this->get_parameter("data_src", data_src);
  this->get_parameter("publish_freq", publish_freq);
  this->get_parameter("output_data_type", output_type);
  this->get_parameter("merge_pointcloud", merge_pointcloud);
  this->get_parameter("diagnostic_frequency", diagnostic_frequency);

  publish_freq = std::clamp(publish_freq, 0.5, 100.0);

  future_ = exit_signal_.get_future();

  /** Lidar data distribute control and lidar data source set */
  lddc_ptr_ = std::make_unique<Lddc>(xfer_format, multi_topic, data_src, output_type, publish_freq, merge_pointcloud);
  lddc_ptr_->SetRosNode(this);

  if (data_src == kSourceRawLidar) {
    DRIVER_INFO(*this, "Data Source is raw lidar.");

    std::string user_config_path;
    this->get_parameter("user_config_path", user_config_path);
    DRIVER_INFO(*this, "Config file : %s", user_config_path.c_str());

    LdsLidar *read_lidar = LdsLidar::GetInstance(publish_freq);
    lddc_ptr_->RegisterLds(static_cast<Lds *>(read_lidar));

    double fov_yaw_start = -10000.0, fov_yaw_stop = -10000.0;
    double fov_pitch_start = -10000.0, fov_pitch_stop = -10000.0;
    this->declare_parameter("fov_yaw_start", fov_yaw_start);
    this->declare_parameter("fov_yaw_stop", fov_yaw_stop);
    this->declare_parameter("fov_pitch_start", fov_pitch_start);
    this->declare_parameter("fov_pitch_stop", fov_pitch_stop);
    this->get_parameter("fov_yaw_start", fov_yaw_start);
    this->get_parameter("fov_yaw_stop", fov_yaw_stop);
    this->get_parameter("fov_pitch_start", fov_pitch_start);
    this->get_parameter("fov_pitch_stop", fov_pitch_stop);
    if (fov_yaw_start > -9999.0 && fov_yaw_stop > -9999.0 && fov_pitch_start > -9999.0 && fov_pitch_stop > -9999.0) {
      read_lidar->SetGlobalFov(fov_yaw_start, fov_yaw_stop, fov_pitch_start, fov_pitch_stop);
      DRIVER_INFO(*this, "Global FOV overriding enabled: yaw[%.2f, %.2f] pitch[%.2f, %.2f]", fov_yaw_start, fov_yaw_stop, fov_pitch_start, fov_pitch_stop);
    }

    if ((read_lidar->InitLdsLidar(user_config_path))) {
      DRIVER_INFO(*this, "Init lds lidar success!");
    } else {
      DRIVER_ERROR(*this, "Init lds lidar fail!");
      throw std::runtime_error("Init lds lidar fail!");
    }

    if (!lddc_ptr_->ValidateFrameIds()) {
      pub_handler().Uninit();
      if (lddc_ptr_ && lddc_ptr_->lds_) lddc_ptr_->lds_->RequestExit();
      throw std::runtime_error("Lidar Frame IDs validation failed. Set the same frame_id for all lidars if merge_pointcloud is true.");
    }
  } else {
    DRIVER_ERROR(*this, "Invalid data src (%d), please check the launch file", data_src);
    throw std::runtime_error("Invalid data src");
  }
src/driver_node.cpp
  pointclouddata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::PointCloudDataPollThread, this);
  imudata_poll_thread_ = std::make_shared<std::thread>(&DriverNode::ImuDataPollThread, this);

  diag_prev_.start_time = std::chrono::steady_clock::now();
  diag_updater_ = std::make_unique<diagnostic_updater::Updater>(this);
  diag_updater_->setPeriod(diagnostic_frequency > 0.0 ? (1.0 / diagnostic_frequency) : 1.0);
  diag_updater_->setHardwareID("localization_3d");
  diag_updater_->add("Livox Status", this, &DriverNode::ProduceDiagnostics);
}

}  // namespace livox_ros

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(livox_ros::DriverNode)

void DriverNode::PointCloudDataPollThread()
{
  if (future_.wait_for(std::chrono::seconds(3)) != std::future_status::timeout) {
    return;
  }
  std::future_status status;
  do {
    lddc_ptr_->DistributePointCloudData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}

void DriverNode::ImuDataPollThread()
{
  if (future_.wait_for(std::chrono::seconds(3)) != std::future_status::timeout) {
    return;
  }
  std::future_status status;
  do {
    lddc_ptr_->DistributeImuData();
    status = future_.wait_for(std::chrono::microseconds(0));
  } while (status == std::future_status::timeout);
}
