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

#include "parse_livox_lidar_cfg.h"

#include <arpa/inet.h>
#include <cmath>
#include <iostream>

namespace livox_ros {

bool LivoxLidarConfigParser::Parse(std::vector<UserLivoxLidarConfig> &lidar_configs) {
  FILE* raw_file = std::fopen(path_.c_str(), "rb");
  if (!raw_file) {
    std::cout << "failed to open config file: " << path_ << std::endl;
    return false;
  }

  lidar_configs.clear();
  char read_buffer[kMaxBufferSize];
  rapidjson::FileReadStream config_file(raw_file, read_buffer, sizeof(read_buffer));
  rapidjson::Document doc;

  do {
    if (doc.ParseStream(config_file).HasParseError()) {
      std::cout << "failed to parse config jason" << std::endl;
      break;
    }
    if (!doc.HasMember("lidar_configs") ||
        !doc["lidar_configs"].IsArray() ||
        0 == doc["lidar_configs"].Size()) {
      std::cout << "there is no user-defined config" << std::endl;
      break;
    }
    if (!ParseUserConfigs(doc, lidar_configs)) {
      std::cout << "failed to parse basic configs" << std::endl;
      break;
    }
    std::fclose(raw_file);
    return true;
  } while (false);

  std::fclose(raw_file);
  return false;
}

bool LivoxLidarConfigParser::ParseUserConfigs(const rapidjson::Document &doc,
                                              std::vector<UserLivoxLidarConfig> &user_configs) {
  const rapidjson::Value &lidar_configs = doc["lidar_configs"];
  for (auto &config : lidar_configs.GetArray()) {
    if (!config.HasMember("ip")) {
      continue;
    }
    UserLivoxLidarConfig user_config;

    // parse user configs
    if (config["ip"].IsString()) {
      std::string ip_str = config["ip"].GetString();
      user_config.handle = IpStringToNum(ip_str);
      if (user_config.handle == INADDR_NONE || user_config.handle == 0) {
        std::cout << "invalid lidar ip: " << ip_str << std::endl;
        continue;
      }
    } else {
      continue;
    }

    if (!config.HasMember("pcl_data_type") || !config["pcl_data_type"].IsInt()) {
      user_config.pcl_data_type = -1;
    } else {
      user_config.pcl_data_type = static_cast<int8_t>(config["pcl_data_type"].GetInt());
    }
    if (!config.HasMember("pattern_mode") || !config["pattern_mode"].IsInt()) {
      user_config.pattern_mode = -1;
    } else {
      user_config.pattern_mode = static_cast<int8_t>(config["pattern_mode"].GetInt());
    }
    if (!config.HasMember("blind_spot_set") || !config["blind_spot_set"].IsInt()) {
      user_config.blind_spot_set = -1;
    } else {
      user_config.blind_spot_set = static_cast<int32_t>(config["blind_spot_set"].GetInt());
    }
    if (!config.HasMember("dual_emit_en") || !config["dual_emit_en"].IsInt()) {
      user_config.dual_emit_en = -1;
    } else {
      user_config.dual_emit_en = static_cast<uint8_t>(config["dual_emit_en"].GetInt());
    }
    if (!config.HasMember("extrinsic_parameter") || !config["extrinsic_parameter"].IsObject()) {
      memset(&user_config.extrinsic_param, 0, sizeof(user_config.extrinsic_param));
    } else {
      auto &value = config["extrinsic_parameter"];
      if (!ParseExtrinsics(value, user_config.extrinsic_param)) {
        memset(&user_config.extrinsic_param, 0, sizeof(user_config.extrinsic_param));
        std::cout << "failed to parse extrinsic parameters, ip: "
                  << IpNumToString(user_config.handle) << std::endl;
      }
    }
    if (config.HasMember("frame_id") && config["frame_id"].IsString()) {
      user_config.frame_id = config["frame_id"].GetString();
    }
    if (config.HasMember("fov_cfg0") && config["fov_cfg0"].IsObject()) {
      auto& fov = config["fov_cfg0"];
      user_config.fov_cfg0.yaw_start = fov.HasMember("yaw_start") ? (fov["yaw_start"].IsNumber() ? fov["yaw_start"].GetDouble() * 100 : 0) : 0;
      user_config.fov_cfg0.yaw_stop = fov.HasMember("yaw_stop") ? (fov["yaw_stop"].IsNumber() ? fov["yaw_stop"].GetDouble() * 100 : 0) : 0;
      user_config.fov_cfg0.pitch_start = fov.HasMember("pitch_start") ? (fov["pitch_start"].IsNumber() ? fov["pitch_start"].GetDouble() * 100 : 0) : 0;
      user_config.fov_cfg0.pitch_stop = fov.HasMember("pitch_stop") ? (fov["pitch_stop"].IsNumber() ? fov["pitch_stop"].GetDouble() * 100 : 0) : 0;
      user_config.fov_cfg0.rsvd = 0;
      user_config.set_fov_cfg0 = true;
    } else {
      user_config.set_fov_cfg0 = false;
      user_config.fov_cfg0.yaw_start = 0;
      user_config.fov_cfg0.yaw_stop = 0;
      user_config.fov_cfg0.pitch_start = 0;
      user_config.fov_cfg0.pitch_stop = 0;
      user_config.fov_cfg0.rsvd = 0;
    }

    if (config.HasMember("fov_en") && config["fov_en"].IsInt()) {
      user_config.fov_en = static_cast<uint8_t>(config["fov_en"].GetInt());
      user_config.set_fov_en = true;

      if (!user_config.set_fov_cfg0 && user_config.fov_en != 0) {
        std::cout << "Warning: fov_en is set to " << (int)user_config.fov_en
                  << " but fov_cfg0 is missing. Forcing fov_en to 0 to prevent pointcloud dropping." << std::endl;
        user_config.fov_en = 0;
      }
    } else {
      if (!user_config.set_fov_cfg0) {
        user_config.fov_en = 0;
        user_config.set_fov_en = true;
      } else {
        user_config.fov_en = 1; // enable software fov by default if fov_cfg0 is provided but fov_en missing
        user_config.set_fov_en = true;
      }
    }

    if (config.HasMember("point_step") && config["point_step"].IsInt()) {
      int step = config["point_step"].GetInt();
      if (step <= 0) {
        user_config.point_step = 1;
      } else {
        user_config.point_step = static_cast<uint32_t>(step);
      }
    } else {
      user_config.point_step = 1;
    }

    user_config.set_bits = 0;
    user_config.get_bits = 0;

    user_configs.push_back(user_config);
  }

  if (0 == user_configs.size()) {
    std::cout << "no valid base configs" << std::endl;
    return false;
  }
  std::cout << "successfully parse base config, counts: "
            << user_configs.size() << std::endl;
  return true;
}

bool LivoxLidarConfigParser::ParseExtrinsics(const rapidjson::Value &value,
                                             ExtParameter &param) {
  if (!value.HasMember("roll") || !value["roll"].IsNumber()) {
    param.roll = 0.0f;
  } else {
    param.roll = static_cast<float>(value["roll"].GetDouble());
  }
  if (!value.HasMember("pitch") || !value["pitch"].IsNumber()) {
    param.pitch = 0.0f;
  } else {
    param.pitch = static_cast<float>(value["pitch"].GetDouble());
  }
  if (!value.HasMember("yaw") || !value["yaw"].IsNumber()) {
    param.yaw = 0.0f;
  } else {
    param.yaw = static_cast<float>(value["yaw"].GetDouble());
  }
  if (!value.HasMember("x") || !value["x"].IsNumber()) {
    param.x = 0;
  } else {
    param.x = static_cast<int32_t>(std::lround(value["x"].GetDouble()));
  }
  if (!value.HasMember("y") || !value["y"].IsNumber()) {
    param.y = 0;
  } else {
    param.y = static_cast<int32_t>(std::lround(value["y"].GetDouble()));
  }
  if (!value.HasMember("z") || !value["z"].IsNumber()) {
    param.z = 0;
  } else {
    param.z = static_cast<int32_t>(std::lround(value["z"].GetDouble()));
  }

  return true;
}

} // namespace livox_ros
