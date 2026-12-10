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

#include "livox_lidar_callback.h"

#include <cmath>
#include <string>
#include <thread>
#include <iostream>
#include <map>
#include <mutex>

#include "rapidjson/document.h"

namespace livox_ros {

static void MarkConfigBitDone(LdsLidar* lds_lidar, LidarDevice* lidar_device, uint32_t bit) {
  std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
  lidar_device->livox_config.set_bits &= ~bit;
  if (!lidar_device->livox_config.set_bits) {
    lidar_device->connect_state.store(kConnectStateSampling, std::memory_order_release);
  }
}

static std::mutex work_mode_mutex;
static std::map<uint32_t, int> work_mode_retries;

static std::mutex config_retries_mutex;
static std::map<uint32_t, int> data_type_retries;
static std::map<uint32_t, int> pattern_mode_retries;
static std::map<uint32_t, int> blind_spot_retries;
static std::map<uint32_t, int> dual_emit_retries;
static std::map<uint32_t, int> attitude_retries;
static std::map<uint32_t, int> imu_enable_retries;

void LivoxLidarCallback::ResetRetries() {
  {
    std::lock_guard<std::mutex> lock(work_mode_mutex);
    work_mode_retries.clear();
  }
  {
    std::lock_guard<std::mutex> lock(config_retries_mutex);
    data_type_retries.clear();
    pattern_mode_retries.clear();
    blind_spot_retries.clear();
    dual_emit_retries.clear();
    attitude_retries.clear();
    imu_enable_retries.clear();
  }
}


void LivoxLidarCallback::LidarInfoCallback(const uint32_t handle,
                                           const uint8_t /*dev_type*/,
                                           const char* info,
                                           void* client_data) {
  if (info == nullptr || client_data == nullptr) {
    return;
  }

  LidarDevice* lidar_device = GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    return;
  }

  rapidjson::Document doc;
  doc.Parse(info);
  if (doc.HasParseError() || !doc.IsObject()) {
    return;
  }

  bool updated = false;
  if (doc.HasMember("core_temp") && doc["core_temp"].IsNumber()) {
    double raw_temp = doc["core_temp"].GetDouble();
    int32_t temp_x100 = (std::fabs(raw_temp) > 200.0)
        ? static_cast<int32_t>(std::lround(raw_temp))
        : static_cast<int32_t>(std::lround(raw_temp * 100.0));
    lidar_device->diag.core_temp_c_x100.store(temp_x100, std::memory_order_relaxed);
    updated = true;
  }

  if (doc.HasMember("hms_code") && doc["hms_code"].IsArray()) {
    uint32_t active = 0;
    uint32_t max_level = 0;
    uint32_t worst_code = 0;
    const auto& arr = doc["hms_code"].GetArray();
    for (rapidjson::SizeType i = 0; i < arr.Size(); ++i) {
      if (!arr[i].IsUint()) continue;
      uint32_t code = arr[i].GetUint();
      if (code == 0) continue;
      ++active;
      uint32_t level = code & 0xFFu;
      if (level >= max_level) {
        max_level = level;
        worst_code = code;
      }
    }
    lidar_device->diag.hms_active_count.store(active, std::memory_order_relaxed);
    lidar_device->diag.hms_max_level.store(max_level, std::memory_order_relaxed);
    lidar_device->diag.hms_last_code.store(worst_code, std::memory_order_relaxed);
    updated = true;
  }

  if (updated) {
    lidar_device->diag.has_hw_status.store(true, std::memory_order_release);
  }
}

void LivoxLidarCallback::LidarInfoChangeCallback(const uint32_t handle,
                                                 const LivoxLidarInfo* info,
                                                 void* client_data) {
  if (client_data == nullptr) {
    std::cout << "lidar info change callback failed, client data is nullptr" << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);

  LidarDevice* lidar_device = GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "found lidar not defined in the user-defined config, ip: " << IpNumToString(handle) << std::endl;
    // add lidar device
    uint8_t index = 0;
    int8_t ret = lds_lidar->cache_index_.GetFreeIndex(kLivoxLidarType, handle, index);
    if (ret != 0) {
      std::cout << "failed to add lidar device, lidar ip: " << IpNumToString(handle) << std::endl;
      return;
    }
    LidarDevice *p_lidar = &(lds_lidar->lidars_[index]);
    p_lidar->lidar_type = kLivoxLidarType;
    p_lidar->handle = handle;
    p_lidar->connect_state = kConnectStateSampling;
  } else {
    // set the lidar according to the user-defined config
    const UserLivoxLidarConfig& config = lidar_device->livox_config;

    // lock for modify the lidar device set_bits
    {
      std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
      if (config.pcl_data_type != -1 ) {
        lidar_device->livox_config.set_bits |= kConfigDataType;
        SetLivoxLidarPclDataType(handle, static_cast<LivoxLidarPointDataType>(config.pcl_data_type),
                                 LivoxLidarCallback::SetDataTypeCallback, lds_lidar);
        std::cout << "set pcl data type, handle: " << handle << ", data type: "
                  << static_cast<int32_t>(config.pcl_data_type) << std::endl;
      }
      if (config.pattern_mode != -1) {
        lidar_device->livox_config.set_bits |= kConfigScanPattern;
        SetLivoxLidarScanPattern(handle, static_cast<LivoxLidarScanPattern>(config.pattern_mode),
                                 LivoxLidarCallback::SetPatternModeCallback, lds_lidar);
        std::cout << "set scan pattern, handle: " << handle << ", scan pattern: "
                  << static_cast<int32_t>(config.pattern_mode) << std::endl;
      }
      if (config.blind_spot_set != -1) {
        lidar_device->livox_config.set_bits |= kConfigBlindSpot;
        SetLivoxLidarBlindSpot(handle, config.blind_spot_set,
                               LivoxLidarCallback::SetBlindSpotCallback, lds_lidar);

        std::cout << "set blind spot, handle: " << handle << ", blind spot distance: "
                  << config.blind_spot_set << std::endl;
      }
      if (config.set_fov_cfg0) {
        // SOFTWARE FOV INSTEAD OF HARDWARE
        // lidar_device->livox_config.set_bits |= kConfigFovCfg0;
        // SetLivoxLidarFovCfg0(handle, const_cast<FovCfg*>(&config.fov_cfg0), LivoxLidarCallback::SetFovCfg0Callback, lds_lidar);
        std::cout << "set fov_cfg0 (software), handle: " << handle << std::endl;
      }
      if (config.dual_emit_en != -1) {
        lidar_device->livox_config.set_bits |= kConfigDualEmit;
        SetLivoxLidarDualEmit(handle, (config.dual_emit_en == 0 ? false : true),
                              LivoxLidarCallback::SetDualEmitCallback, lds_lidar);
        std::cout << "set dual emit mode, handle: " << handle << ", enable dual emit: "
                  << static_cast<int32_t>(config.dual_emit_en) << std::endl;
      }
      if (!lidar_device->livox_config.set_bits) {
        lidar_device->connect_state = kConnectStateSampling;
      }
    } // free lock for set_bits

    // enable fov
    if (config.set_fov_en) {
        // ALWAYS DISABLE HARDWARE FOV
        EnableLivoxLidarFov(handle, 0, LivoxLidarCallback::EnableFovCallback, lds_lidar);
        std::cout << "FORCE DISABLE hardware fov, handle: " << handle << std::endl;
    }

    // set extrinsic params into lidar
    LivoxLidarInstallAttitude attitude {
      config.extrinsic_param.roll,
      config.extrinsic_param.pitch,
      config.extrinsic_param.yaw,
      config.extrinsic_param.x,
      config.extrinsic_param.y,
      config.extrinsic_param.z
    };
    SetLivoxLidarInstallAttitude(config.handle, &attitude,
                                 LivoxLidarCallback::SetAttitudeCallback, lds_lidar);
  }

  std::cout << "begin to change work mode to 'Normal', handle: " << handle << std::endl;
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeChangedCallback, lds_lidar);
  EnableLivoxLidarImuData(handle, LivoxLidarCallback::EnableLivoxLidarImuDataCallback, lds_lidar);
  return;
}

void LivoxLidarCallback::WorkModeChangedCallback(livox_status status,
                                                 uint32_t handle,
                                                 LivoxLidarAsyncControlResponse *response,
                                                 void *client_data) {
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar && lds_lidar->IsRequestExit()) return;

  if (status != kLivoxLidarStatusSuccess) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(work_mode_mutex);
      retries = ++work_mode_retries[handle];
    }

    if (retries > 5) {
      std::cout << "failed to change work mode after 5 retries, handle: " << handle << std::endl;
      return;
    }

    std::cout << "failed to change work mode, handle: " << handle << ", try again (" << retries << "/5)..."<< std::endl;
    std::thread([handle, lds_lidar]() {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      if (!lds_lidar) return;
      std::lock_guard<std::mutex> lock(lds_lidar->async_cmd_mutex_);
      if (lds_lidar->IsRequestExit()) return;
      SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeChangedCallback, lds_lidar);
    }).detach();
    return;
  }

  {
    std::lock_guard<std::mutex> lock(work_mode_mutex);
    work_mode_retries[handle] = 0;
  }
  std::cout << "successfully change work mode, handle: " << handle << std::endl;
  return;
}

void LivoxLidarCallback::SetDataTypeCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set data type since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar->IsRequestExit()) return;

  if (status == kLivoxLidarStatusSuccess) {
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      data_type_retries[handle] = 0;
    }
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigDataType));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set data type, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      retries = ++data_type_retries[handle];
    }
    if (retries > 5) {
      std::cout << "set data type timeout after 5 retries, handle: " << handle << std::endl;
      MarkConfigBitDone(lds_lidar, lidar_device, kConfigDataType);
      return;
    }
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarPclDataType(handle, static_cast<LivoxLidarPointDataType>(config.pcl_data_type),
                             LivoxLidarCallback::SetDataTypeCallback, client_data);
    std::cout << "set data type timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    if (response == nullptr) {
      std::cout << "failed to set data type, handle: " << handle
                << ", response is nullptr" << std::endl;
    } else {
      std::cout << "failed to set data type, handle: " << handle
                << ", return code: " << response->ret_code
                << ", error key: " << response->error_key << std::endl;
    }
    MarkConfigBitDone(lds_lidar, lidar_device, kConfigDataType);
  }
  return;
}

void LivoxLidarCallback::SetPatternModeCallback(livox_status status, uint32_t handle,
                                                LivoxLidarAsyncControlResponse *response,
                                                void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set pattern mode since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar->IsRequestExit()) return;

  if (status == kLivoxLidarStatusSuccess) {
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      pattern_mode_retries[handle] = 0;
    }
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigScanPattern));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set pattern mode, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      retries = ++pattern_mode_retries[handle];
    }
    if (retries > 5) {
      std::cout << "set pattern mode timeout after 5 retries, handle: " << handle << std::endl;
      MarkConfigBitDone(lds_lidar, lidar_device, kConfigScanPattern);
      return;
    }
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarScanPattern(handle, static_cast<LivoxLidarScanPattern>(config.pattern_mode),
                             LivoxLidarCallback::SetPatternModeCallback, client_data);
    std::cout << "set pattern mode timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    if (response == nullptr) {
      std::cout << "failed to set pattern mode, handle: " << handle
                << ", response is nullptr" << std::endl;
    } else {
      std::cout << "failed to set pattern mode, handle: " << handle
                << ", return code: " << response->ret_code
                << ", error key: " << response->error_key << std::endl;
    }
    MarkConfigBitDone(lds_lidar, lidar_device, kConfigScanPattern);
  }
  return;
}

void LivoxLidarCallback::SetBlindSpotCallback(livox_status status, uint32_t handle,
                                              LivoxLidarAsyncControlResponse *response,
                                              void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set blind spot since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar->IsRequestExit()) return;

  if (status == kLivoxLidarStatusSuccess) {
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      blind_spot_retries[handle] = 0;
    }
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigBlindSpot));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set blind spot, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      retries = ++blind_spot_retries[handle];
    }
    if (retries > 5) {
      std::cout << "set blind spot timeout after 5 retries, handle: " << handle << std::endl;
      MarkConfigBitDone(lds_lidar, lidar_device, kConfigBlindSpot);
      return;
    }
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarBlindSpot(handle, config.blind_spot_set,
                           LivoxLidarCallback::SetBlindSpotCallback, client_data);
    std::cout << "set blind spot timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    if (response == nullptr) {
      std::cout << "failed to set blind spot, handle: " << handle
                << ", response is nullptr" << std::endl;
    } else {
      std::cout << "failed to set blind spot, handle: " << handle
                << ", return code: " << response->ret_code
                << ", error key: " << response->error_key << std::endl;
    }
    MarkConfigBitDone(lds_lidar, lidar_device, kConfigBlindSpot);
  }
  return;
}

void LivoxLidarCallback::EnableFovCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  if (status == kLivoxLidarStatusSuccess) {
    std::cout << "successfully set fov, handle: " << handle << std::endl;
  } else {
    if (response == nullptr) {
      std::cout << "failed to set fov, handle: " << handle << ", response is nullptr" << std::endl;
      return;
    }
    std::cout << "failed to set fov, handle: " << handle
              << ", return code: " << response->ret_code
              << ", error key: " << response->error_key << std::endl;
  }
  return;
}

void LivoxLidarCallback::SetDualEmitCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set dual emit mode since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }

  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar->IsRequestExit()) return;
  if (status == kLivoxLidarStatusSuccess) {
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      dual_emit_retries[handle] = 0;
    }
    std::lock_guard<std::mutex> lock(lds_lidar->config_mutex_);
    lidar_device->livox_config.set_bits &= ~((uint32_t)(kConfigDualEmit));
    if (!lidar_device->livox_config.set_bits) {
      lidar_device->connect_state = kConnectStateSampling;
    }
    std::cout << "successfully set dual emit mode, handle: " << handle
              << ", set_bit: " << lidar_device->livox_config.set_bits << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      retries = ++dual_emit_retries[handle];
    }
    if (retries > 5) {
      std::cout << "set dual emit timeout after 5 retries, handle: " << handle << std::endl;
      MarkConfigBitDone(lds_lidar, lidar_device, kConfigDualEmit);
      return;
    }
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    SetLivoxLidarDualEmit(handle, config.dual_emit_en,
                          LivoxLidarCallback::SetDualEmitCallback, client_data);
    std::cout << "set dual emit mode timeout, handle: " << handle
              << ", try again..." << std::endl;
  } else {
    if (response == nullptr) {
      std::cout << "failed to set dual emit mode, handle: " << handle
                << ", response is nullptr" << std::endl;
    } else {
      std::cout << "failed to set dual emit mode, handle: " << handle
                << ", return code: " << response->ret_code
                << ", error key: " << response->error_key << std::endl;
    }
    MarkConfigBitDone(lds_lidar, lidar_device, kConfigDualEmit);
  }
  return;
}

void LivoxLidarCallback::SetAttitudeCallback(livox_status status, uint32_t handle,
                                             LivoxLidarAsyncControlResponse *response,
                                             void *client_data) {
  LidarDevice* lidar_device =  GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to set lidar attitude since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }

  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar->IsRequestExit()) return;
  if (status == kLivoxLidarStatusSuccess) {
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      attitude_retries[handle] = 0;
    }
    std::cout << "successfully set lidar attitude, ip: " << IpNumToString(handle) << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      retries = ++attitude_retries[handle];
    }
    if (retries > 5) {
      std::cout << "set lidar attitude timeout after 5 retries, ip: " << IpNumToString(handle) << std::endl;
      return;
    }
    std::cout << "set lidar attitude timeout, ip: " << IpNumToString(handle)
              << ", try again..." << std::endl;
    const UserLivoxLidarConfig& config = lidar_device->livox_config;
    LivoxLidarInstallAttitude attitude {
      config.extrinsic_param.roll,
      config.extrinsic_param.pitch,
      config.extrinsic_param.yaw,
      config.extrinsic_param.x,
      config.extrinsic_param.y,
      config.extrinsic_param.z
    };
    SetLivoxLidarInstallAttitude(config.handle, &attitude,
                                 LivoxLidarCallback::SetAttitudeCallback, lds_lidar);
  } else {
    std::cout << "failed to set lidar attitude, ip: " << IpNumToString(handle) << std::endl;
  }
}

void LivoxLidarCallback::EnableLivoxLidarImuDataCallback(livox_status status, uint32_t handle,
                                                         LivoxLidarAsyncControlResponse *response,
                                                         void *client_data) {
  LidarDevice* lidar_device = GetLidarDevice(handle, client_data);
  if (lidar_device == nullptr) {
    std::cout << "failed to enable lidar IMU data since no lidar device found, handle: "
              << handle << std::endl;
    return;
  }
  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  if (lds_lidar->IsRequestExit()) {
    return;
  }

  if (status == kLivoxLidarStatusSuccess) {
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      imu_enable_retries[handle] = 0;
    }
    std::cout << "successfully enable Livox Lidar imu, ip: " << IpNumToString(handle) << std::endl;
  } else if (status == kLivoxLidarStatusTimeout) {
    int retries = 0;
    {
      std::lock_guard<std::mutex> lock(config_retries_mutex);
      retries = ++imu_enable_retries[handle];
    }
    if (retries > 5) {
      std::cout << "enable Livox Lidar imu timeout after 5 retries, ip: "
                << IpNumToString(handle) << std::endl;
      return;
    }
    std::cout << "enable Livox Lidar imu timeout, ip: " << IpNumToString(handle)
              << ", try again (" << retries << "/5)..." << std::endl;
    EnableLivoxLidarImuData(handle, LivoxLidarCallback::EnableLivoxLidarImuDataCallback, lds_lidar);
  } else {
    if (response == nullptr) {
      std::cout << "failed to enable Livox Lidar imu (response is nullptr), ip: "
                << IpNumToString(handle) << std::endl;
    } else {
      std::cout << "failed to enable Livox Lidar imu, ip: " << IpNumToString(handle)
                << ", return code: " << response->ret_code
                << ", error key: " << response->error_key << std::endl;
    }
  }
}

LidarDevice* LivoxLidarCallback::GetLidarDevice(const uint32_t handle, void* client_data) {
  if (client_data == nullptr) {
    std::cout << "failed to get lidar device, client data is nullptr" << std::endl;
    return nullptr;
  }

  LdsLidar* lds_lidar = static_cast<LdsLidar*>(client_data);
  uint8_t index = 0;
  int8_t ret = lds_lidar->cache_index_.GetIndex(kLivoxLidarType, handle, index);
  if (ret != 0) {
    return nullptr;
  }

  return &(lds_lidar->lidars_[index]);
}

} // namespace livox_ros
