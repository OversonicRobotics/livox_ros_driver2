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

#include "driver_node.h"
#include "lddc.h"
#include "comm/pub_handler.h"
#include "call_back/livox_lidar_callback.h"
#include "livox_lidar_api.h"
#include "lds_lidar.h"

#include <cstdio>
#include <string>
#include <vector>

namespace livox_ros {

DriverNode& DriverNode::GetNode() noexcept {
  return *this;
}

DriverNode::~DriverNode() {
  diag_updater_.reset();

  if (pointclouddata_poll_thread_ || imudata_poll_thread_) {
    exit_signal_.set_value();
  }

  if (lddc_ptr_ && lddc_ptr_->lds_) {
    lddc_ptr_->lds_->RequestExit();
  }

  pub_handler().Uninit();

  if (pointclouddata_poll_thread_) pointclouddata_poll_thread_->join();
  if (imudata_poll_thread_) imudata_poll_thread_->join();
}

void DriverNode::ProduceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat) {
  if (!lddc_ptr_ || !lddc_ptr_->lds_) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Driver not initialized");
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  const double uptime_s = std::chrono::duration<double>(now - diag_prev_.start_time).count();
  const bool in_grace_period = uptime_s < 5.0;

  double dt = 0.0;
  if (diag_prev_.initialized) {
    dt = std::chrono::duration<double>(now - diag_prev_.last_time).count();
  }

  Lds* lds = lddc_ptr_->lds_;
  LddcDiagSnapshot lddc_snap;
  lddc_ptr_->GetDiagSnapshot(lddc_snap);

  const uint64_t raw_drops_now = pub_handler().GetRawPacketQueueDrops();
  const uint32_t raw_queue_peak = pub_handler().TakeRawPacketQueuePeak();
  const auto sync_snapshot = pub_handler().GetTimeSyncSnapshot();

  const double expected_freq = lddc_ptr_->GetPublishFreq();
  const double expected_period_ms = (expected_freq > 0.0) ? (1000.0 / expected_freq) : 100.0;

  uint64_t pub_frames_delta = 0;
  uint64_t pub_points_delta = 0;
  uint64_t raw_drops_delta = 0;
  uint64_t merge_partial_delta = 0;
  uint64_t merge_sort_fallback_delta = 0;

  if (diag_prev_.initialized) {
    pub_frames_delta = lddc_snap.pcd_pub_count - diag_prev_.pcd_pub_count;
    pub_points_delta = lddc_snap.pcd_pub_points - diag_prev_.pcd_pub_points;
    raw_drops_delta = raw_drops_now - diag_prev_.raw_packet_drops;
    merge_partial_delta = lddc_snap.merge_partial_count - diag_prev_.merge_partial_count;
    merge_sort_fallback_delta = lddc_snap.merge_sort_fallback_count - diag_prev_.merge_sort_fallback_count;
  }

  const double pcd_pub_hz = (dt > 0.05) ? (static_cast<double>(pub_frames_delta) / dt) : 0.0;
  const double pcd_points_per_msg = (pub_frames_delta > 0)
      ? (static_cast<double>(pub_points_delta) / static_cast<double>(pub_frames_delta))
      : 0.0;
  const double pcd_max_gap_ms = static_cast<double>(lddc_snap.pcd_max_gap_us) / 1000.0;
  const double merge_time_skew_ms = static_cast<double>(lddc_snap.merge_skew_max_us) / 1000.0;

  int configured_lidars = 0;
  int connected_lidars = 0;
  bool all_ptp_synced = true;
  bool any_lidar_low_rate = false;
  uint32_t worst_hms_level = 0;
  double max_lidar_temp_c = -1000.0;
  uint64_t total_pcd_queue_drops_delta = 0;
  uint64_t total_imu_queue_drops_delta = 0;

  auto fmt = [](const char* spec, double val) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), spec, val);
    return std::string(buf);
  };

  for (uint32_t i = 0; i < kMaxSourceLidar; ++i) {
    const LidarDevice& lidar = lds->lidars_[i];
    if (lidar.handle == 0) {
      continue;
    }

    const int slot = configured_lidars++;
    const bool connected = (lidar.connect_state.load(std::memory_order_acquire) == kConnectStateSampling);
    if (connected) {
      ++connected_lidars;
    }

    auto sync_it = sync_snapshot.find(lidar.handle);
    const bool ptp_synced = (sync_it != sync_snapshot.end()) && sync_it->second;
    if (!ptp_synced) {
      all_ptp_synced = false;
    }

    const uint64_t frames_now = lidar.diag.pcd_frames.load(std::memory_order_relaxed);
    const uint64_t points_now = lidar.diag.pcd_points.load(std::memory_order_relaxed);
    const uint64_t imu_now = lidar.diag.imu_samples.load(std::memory_order_relaxed);
    const uint64_t pcd_drops_now = lidar.diag.pcd_queue_drops.load(std::memory_order_relaxed);
    const uint64_t imu_drops_now = lidar.diag.imu_queue_drops.load(std::memory_order_relaxed);

    uint64_t frames_delta = 0;
    uint64_t points_delta = 0;
    uint64_t imu_delta = 0;
    uint64_t pcd_drops_delta = 0;
    uint64_t imu_drops_delta = 0;
    if (diag_prev_.initialized) {
      frames_delta = frames_now - diag_prev_.pcd_frames[i];
      points_delta = points_now - diag_prev_.pcd_points[i];
      imu_delta = imu_now - diag_prev_.imu_samples[i];
      pcd_drops_delta = pcd_drops_now - diag_prev_.pcd_queue_drops[i];
      imu_drops_delta = imu_drops_now - diag_prev_.imu_queue_drops[i];
    }

    diag_prev_.pcd_frames[i] = frames_now;
    diag_prev_.pcd_points[i] = points_now;
    diag_prev_.imu_samples[i] = imu_now;
    diag_prev_.pcd_queue_drops[i] = pcd_drops_now;
    diag_prev_.imu_queue_drops[i] = imu_drops_now;

    total_pcd_queue_drops_delta += pcd_drops_delta;
    total_imu_queue_drops_delta += imu_drops_delta;

    const double lidar_hz = (dt > 0.05) ? (static_cast<double>(frames_delta) / dt) : 0.0;
    const double lidar_points = (frames_delta > 0)
        ? (static_cast<double>(points_delta) / static_cast<double>(frames_delta))
        : 0.0;
    const double lidar_imu_hz = (dt > 0.05) ? (static_cast<double>(imu_delta) / dt) : 0.0;

    if (!in_grace_period && dt > 0.05 && lidar_hz < 0.5 * expected_freq) {
      any_lidar_low_rate = true;
    }

    const std::string pfx = "lidar_" + std::to_string(slot) + "_";
    stat.add(pfx + "ip", IpNumToString(lidar.handle));
    stat.add(pfx + "connected", connected ? "true" : "false");
    stat.add(pfx + "ptp_sync", ptp_synced ? "true" : "false");
    stat.add(pfx + "point_decimation", lidar.livox_config.point_step);
    stat.add(pfx + "hz", fmt("%.2f", lidar_hz));
    stat.add(pfx + "points", fmt("%.0f", lidar_points));
    stat.add(pfx + "imu_hz", fmt("%.1f", lidar_imu_hz));

    if (lidar.diag.has_hw_status.load(std::memory_order_acquire)) {
      const double temp_c = static_cast<double>(lidar.diag.core_temp_c_x100.load(std::memory_order_relaxed)) / 100.0;
      const uint32_t hms_cnt = lidar.diag.hms_active_count.load(std::memory_order_relaxed);
      const uint32_t hms_lvl = lidar.diag.hms_max_level.load(std::memory_order_relaxed);
      const uint32_t hms_code = lidar.diag.hms_last_code.load(std::memory_order_relaxed);
      if (temp_c > max_lidar_temp_c) {
        max_lidar_temp_c = temp_c;
      }
      if (hms_lvl > worst_hms_level) {
        worst_hms_level = hms_lvl;
      }
      stat.add(pfx + "temp_c", fmt("%.1f", temp_c));
      stat.add(pfx + "hms_errors", hms_cnt);
      if (hms_code != 0) {
        char hex_buf[16];
        std::snprintf(hex_buf, sizeof(hex_buf), "0x%08X", hms_code);
        stat.add(pfx + "hms_code", std::string(hex_buf));
      } else {
        stat.add(pfx + "hms_code", "none");
      }
    }
  }

  if (configured_lidars == 0 || connected_lidars == 0) {
    all_ptp_synced = false;
  }

  diag_prev_.initialized = true;
  diag_prev_.last_time = now;
  diag_prev_.pcd_pub_count = lddc_snap.pcd_pub_count;
  diag_prev_.pcd_pub_points = lddc_snap.pcd_pub_points;
  diag_prev_.raw_packet_drops = raw_drops_now;
  diag_prev_.merge_partial_count = lddc_snap.merge_partial_count;
  diag_prev_.merge_sort_fallback_count = lddc_snap.merge_sort_fallback_count;

  stat.add("configured_lidars", configured_lidars);
  stat.add("connected_lidars", connected_lidars);
  stat.add("all_ptp_synced", all_ptp_synced ? "true" : "false");
  stat.add("pcd_subscribers", lddc_snap.pcd_subscribers);
  stat.add("pcd_pub_hz", fmt("%.2f", pcd_pub_hz));
  stat.add("pcd_max_gap_ms", fmt("%.2f", pcd_max_gap_ms));
  stat.add("pcd_points_per_msg", fmt("%.0f", pcd_points_per_msg));

  if (lddc_ptr_->IsMergePointcloud()) {
    const double merge_sort_fallback_pct = (pub_frames_delta > 0)
        ? (100.0 * static_cast<double>(merge_sort_fallback_delta) / static_cast<double>(pub_frames_delta))
        : 0.0;
    stat.add("merge_time_skew_ms", fmt("%.2f", merge_time_skew_ms));
    stat.add("merge_partial_delta", merge_partial_delta);
    stat.add("merge_sort_fallback_%", fmt("%.1f", merge_sort_fallback_pct));
  }

  stat.add("raw_packet_queue_peak", raw_queue_peak);
  stat.add("raw_packet_queue_drops_delta", raw_drops_delta);
  stat.add("pcd_queue_drops_delta", total_pcd_queue_drops_delta);
  stat.add("imu_queue_drops_delta", total_imu_queue_drops_delta);

  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  if (in_grace_period) {
    if (connected_lidars == configured_lidars && configured_lidars > 0) {
      stat.summary(DS::OK, "Livox driver initializing (all LiDARs connected)");
    } else {
      stat.summary(DS::WARN, "Livox driver initializing (" + std::to_string(connected_lidars) +
                             "/" + std::to_string(configured_lidars) + " LiDARs connected)");
    }
    return;
  }

  std::vector<std::string> errors;
  std::vector<std::string> warns;

  if (configured_lidars == 0 || connected_lidars == 0) {
    errors.push_back("no LiDAR connected");
  } else if (connected_lidars < configured_lidars) {
    errors.push_back("missing LiDAR (" + std::to_string(connected_lidars) + "/" +
                     std::to_string(configured_lidars) + ")");
  }
  if (any_lidar_low_rate) {
    errors.push_back("LiDAR frame rate drop");
  }
  if (worst_hms_level >= 3) {
    errors.push_back("LiDAR HMS error");
  }
  if (max_lidar_temp_c >= 75.0) {
    errors.push_back("LiDAR overtemperature (" + fmt("%.1f", max_lidar_temp_c) + " C)");
  }

  if (!all_ptp_synced && connected_lidars > 0) {
    warns.push_back("PTP sync inactive");
  }
  if (raw_drops_delta > 0 || total_pcd_queue_drops_delta > 0 || total_imu_queue_drops_delta > 0) {
    warns.push_back("internal queue drops");
  }
  if (lddc_ptr_->IsMergePointcloud() && merge_partial_delta > 0) {
    warns.push_back("partial merge");
  }
  if (lddc_ptr_->IsMergePointcloud() && merge_time_skew_ms > 20.0) {
    warns.push_back("merge skew " + fmt("%.1f", merge_time_skew_ms) + " ms");
  }
  if (worst_hms_level == 2) {
    warns.push_back("LiDAR HMS warning");
  }
  if (max_lidar_temp_c >= 65.0 && max_lidar_temp_c < 75.0) {
    warns.push_back("LiDAR temp warm (" + fmt("%.1f", max_lidar_temp_c) + " C)");
  }
  if (lddc_snap.pcd_subscribers > 0 && pcd_max_gap_ms > 1.5 * expected_period_ms) {
    warns.push_back("publish gap " + fmt("%.0f", pcd_max_gap_ms) + " ms");
  }

  auto join_msgs = [](const std::vector<std::string>& items) {
    std::string out;
    for (size_t idx = 0; idx < items.size(); ++idx) {
      if (idx > 0) out += "; ";
      out += items[idx];
    }
    return out;
  };

  if (!errors.empty()) {
    stat.summary(DS::ERROR, join_msgs(errors));
  } else if (!warns.empty()) {
    stat.summary(DS::WARN, join_msgs(warns));
  } else {
    stat.summary(DS::OK, "Running optimally");
  }
}

} // namespace livox_ros
