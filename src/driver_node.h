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

#ifndef LIVOX_DRIVER_NODE_H
#define LIVOX_DRIVER_NODE_H

#include <array>
#include <chrono>
#include <memory>

#include <diagnostic_updater/diagnostic_updater.hpp>

#include "include/ros2_headers.h"
#include "comm/comm.h"

namespace livox_ros {

class Lddc;

class DriverNode final : public rclcpp::Node {
 public:
  explicit DriverNode(const rclcpp::NodeOptions& options);
  DriverNode(const DriverNode &) = delete;
  ~DriverNode();
  DriverNode &operator=(const DriverNode &) = delete;

  DriverNode& GetNode() noexcept;

 private:
  struct DiagPrevState {
    bool initialized = false;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point last_time;
    uint64_t pcd_pub_count = 0;
    uint64_t pcd_pub_points = 0;
    uint64_t raw_packet_drops = 0;
    uint64_t merge_partial_count = 0;
    uint64_t merge_sort_fallback_count = 0;
    std::array<uint64_t, kMaxSourceLidar> pcd_frames{};
    std::array<uint64_t, kMaxSourceLidar> pcd_points{};
    std::array<uint64_t, kMaxSourceLidar> imu_samples{};
    std::array<uint64_t, kMaxSourceLidar> pcd_queue_drops{};
    std::array<uint64_t, kMaxSourceLidar> imu_queue_drops{};
  };

  void PointCloudDataPollThread();
  void ImuDataPollThread();
  void ProduceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);

  std::unique_ptr<Lddc> lddc_ptr_;
  std::unique_ptr<diagnostic_updater::Updater> diag_updater_;
  DiagPrevState diag_prev_;
  std::shared_ptr<std::thread> pointclouddata_poll_thread_;
  std::shared_ptr<std::thread> imudata_poll_thread_;
  std::shared_future<void> future_;
  std::promise<void> exit_signal_;
};

} // namespace livox_ros

#endif // LIVOX_DRIVER_NODE_H
