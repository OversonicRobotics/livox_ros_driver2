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

#ifndef LIVOX_ROS_DRIVER2_LDDC_H_
#define LIVOX_ROS_DRIVER2_LDDC_H_

#define LINE std::cout << __FILE__ << ":" << __LINE__ << " " << __FUNCTION__ << "()" << std::endl;

#include "include/livox_ros_driver2.h"

#include "driver_node.h"
#include "lds.h"

namespace livox_ros {

/** Send pointcloud message Data to ros subscriber or save them in rosbag file */
typedef enum {
  kOutputToRos = 0,
  kOutputToRosBagFile = 1,
} DestinationOfMessageOutput;

/** The message type of transfer */
typedef enum {
  kPointCloud2Msg = 0,
  kLivoxCustomMsg = 1,
  kPclPxyziMsg = 2,
  kLivoxImuMsg = 3,
} TransferType;

/** Type-Definitions */
template <typename MessageT> using Publisher = rclcpp::Publisher<MessageT>;
using PublisherPtr = std::shared_ptr<rclcpp::PublisherBase>;
using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
using CustomMsg = oversonic_nav2_msgs::msg::CustomMsg;
using CustomPoint = oversonic_nav2_msgs::msg::CustomPoint;
using ImuMsg = sensor_msgs::msg::Imu;

using PointCloud = pcl::PointCloud<pcl::PointXYZI>;

class DriverNode;

struct LddcDiagSnapshot {
  uint64_t pcd_pub_count = 0;
  uint64_t pcd_pub_points = 0;
  uint64_t pcd_max_gap_us = 0;
  uint64_t merge_skew_max_us = 0;
  uint64_t merge_partial_count = 0;
  uint64_t merge_sort_fallback_count = 0;
  size_t pcd_subscribers = 0;
};

class Lddc final {
 public:
  Lddc(int format, int multi_topic, int data_src, int output_type, double frq,
      bool merge_pointcloud);
  ~Lddc();

  int RegisterLds(Lds *lds);
  bool ValidateFrameIds(void);
  void DistributePointCloudData(void);
  void DistributeImuData(void);
  void PrepareExit(void);

  uint8_t GetTransferFormat(void) { return transfer_format_; }
  uint8_t IsMultiTopic(void) { return use_multi_topic_; }
  bool IsMergePointcloud(void) const { return merge_pointcloud_; }
  double GetPublishFreq(void) const { return publish_frq_; }
  void GetDiagSnapshot(LddcDiagSnapshot& out);
  void SetRosNode(livox_ros::DriverNode *node) { cur_node_ = node; }

  void SetPublishFrq(uint32_t frq) {
    publish_frq_ = frq;
    publish_period_ns_ = kNsPerSecond / publish_frq_;
  }

 public:
  Lds *lds_;

 private:
  void PollingLidarPointCloudData(uint8_t index, LidarDevice *lidar,
                                  std::vector<PointCloud2>& pcd2_buffer, std::vector<CustomMsg>& custom_buffer);
  void PollingLidarImuData(uint8_t index, LidarDevice *lidar);

  void PublishPointcloud2(LidarDataQueue *queue, uint8_t index, std::vector<PointCloud2>& pcd2_buffer);
  void PublishCustomPointcloud(LidarDataQueue *queue, uint8_t index, std::vector<CustomMsg>& custom_buffer);
  void PublishPclMsg(LidarDataQueue *queue, uint8_t index);

  void PublishImuData(LidarImuDataQueue& imu_data_queue, const uint8_t index);

  std::string GetFrameId(uint8_t index) const;
  void InitPointcloud2MsgHeader(PointCloud2& cloud, uint8_t index);
  void InitPointcloud2Msg(const StoragePacket& pkg, PointCloud2& cloud, uint64_t& timestamp, uint8_t index);
  void PublishPointcloud2Data(const uint8_t index, uint64_t timestamp, const PointCloud2& cloud);

  void InitCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg, uint8_t index);
  void FillPointsToCustomMsg(CustomMsg& livox_msg, const StoragePacket& pkg);
  void PublishCustomPointData(const CustomMsg& livox_msg, const uint8_t index);

  void InitPclMsg(const StoragePacket& pkg, PointCloud& cloud, uint64_t& timestamp);
  void FillPointsToPclMsg(const StoragePacket& pkg, PointCloud& pcl_msg);
  void PublishPclData(const uint8_t index, const uint64_t timestamp, const PointCloud& cloud);

  void InitImuMsg(const ImuData& imu_data, ImuMsg& imu_msg, uint64_t& timestamp, uint8_t index);


  PointCloud2 MergeMessages(std::vector<PointCloud2>& buffer);
  CustomMsg MergeMessages(std::vector<CustomMsg>& buffer);

  void RecordPcdPublish(uint32_t points_num);
  static void UpdateAtomicMax(std::atomic<uint64_t>& target, uint64_t val);

  PublisherPtr CreatePublisher(uint8_t msg_type, std::string &topic_name, uint32_t queue_size);
  Publisher<PointCloud2>::SharedPtr GetCurrentPcd2Publisher(uint8_t index);
  Publisher<CustomMsg>::SharedPtr GetCurrentCustomPublisher(uint8_t index);
  Publisher<ImuMsg>::SharedPtr GetCurrentImuPublisher(uint8_t index);

  Publisher<PointCloud2>::SharedPtr merged_pcd_pub_;
  Publisher<CustomMsg>::SharedPtr merged_custom_pub_;

 private:
  struct ImuRotMatrix {
    bool initialized = false;
    double r[3][3] = {};
  };

  uint8_t transfer_format_;
  uint8_t use_multi_topic_;
  uint8_t data_src_;
  uint8_t output_type_;
  double publish_frq_;
  uint32_t publish_period_ns_;
  bool merge_pointcloud_;

  Publisher<PointCloud2>::SharedPtr private_pcd2_pub_[kMaxSourceLidar];
  Publisher<PointCloud2>::SharedPtr global_pcd2_pub_;
  Publisher<CustomMsg>::SharedPtr private_custom_pub_[kMaxSourceLidar];
  Publisher<CustomMsg>::SharedPtr global_custom_pub_;
  Publisher<ImuMsg>::SharedPtr private_imu_pub_[kMaxSourceLidar];
  Publisher<ImuMsg>::SharedPtr global_imu_pub_;

  size_t merged_pcd_sub_count_ = 0;
  size_t merged_custom_sub_count_ = 0;
  size_t private_pub_sub_count_[kMaxSourceLidar] = {};
  size_t global_pub_sub_count_ = 0;
  size_t private_imu_sub_count_[kMaxSourceLidar] = {};
  size_t global_imu_sub_count_ = 0;

  ImuRotMatrix imu_rot_cache_[kMaxSourceLidar];

  std::atomic<uint64_t> pcd_pub_count_{0};
  std::atomic<uint64_t> pcd_pub_points_{0};
  std::atomic<int64_t> last_pcd_pub_ns_{0};
  std::atomic<uint64_t> pcd_max_gap_us_{0};
  std::atomic<uint64_t> merge_skew_max_us_{0};
  std::atomic<uint64_t> merge_partial_count_{0};
  std::atomic<uint64_t> merge_sort_fallback_count_{0};
  std::atomic<size_t> last_pcd_sub_count_{0};

  livox_ros::DriverNode *cur_node_;
};

}  // namespace livox_ros

#endif // LIVOX_ROS_DRIVER2_LDDC_H_
