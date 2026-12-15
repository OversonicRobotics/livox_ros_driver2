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

#include "cache_index.h"
#include "livox_lidar_def.h"

namespace livox_ros {

CacheIndex::CacheIndex() {
  slots_.fill(IndexSlot{});
}

int8_t CacheIndex::GetFreeIndex(const uint8_t livox_lidar_type, const uint32_t handle, uint8_t& index) {
  uint64_t key = 0;
  int8_t ret = GenerateIndexKey(livox_lidar_type, handle, key);
  if (ret != 0) {
    return -1;
  }

  std::lock_guard<std::mutex> lock(index_mutex_);
  int free_slot = -1;
  for (size_t i = 0; i < kMaxSourceLidar; ++i) {
    if (slots_[i].used) {
      if (slots_[i].key == key) {
        index = static_cast<uint8_t>(i);
        return 0;
      }
    } else if (free_slot < 0) {
      free_slot = static_cast<int>(i);
    }
  }

  if (free_slot >= 0) {
    printf("GetFreeIndex key:livox_lidar_%u.\n", handle);
    slots_[free_slot].used = true;
    slots_[free_slot].key = key;
    index = static_cast<uint8_t>(free_slot);
    return 0;
  }
  return -1;
}

int8_t CacheIndex::GenerateIndexKey(const uint8_t livox_lidar_type, const uint32_t handle, uint64_t& key) {
  if (livox_lidar_type == kLivoxLidarType) {
    key = (static_cast<uint64_t>(livox_lidar_type) << 32) | static_cast<uint64_t>(handle);
  } else {
    printf("Can not generate index, the livox lidar type is unknown, the livox lidar type:%u\n", livox_lidar_type);
    return -1;
  }
  return 0;
}

int8_t CacheIndex::GetIndex(const uint8_t livox_lidar_type, const uint32_t handle, uint8_t& index) {
  uint64_t key = 0;
  int8_t ret = GenerateIndexKey(livox_lidar_type, handle, key);
  if (ret != 0) {
    return -1;
  }

  std::lock_guard<std::mutex> lock(index_mutex_);
  for (size_t i = 0; i < kMaxSourceLidar; ++i) {
    if (slots_[i].used && slots_[i].key == key) {
      index = static_cast<uint8_t>(i);
      return 0;
    }
  }
  printf("Can not get index, the livox lidar type:%u, handle:%u\n", livox_lidar_type, handle);
  return -1;
}

int8_t CacheIndex::LvxGetIndex(const uint8_t livox_lidar_type, const uint32_t handle, uint8_t& index) {
  return GetFreeIndex(livox_lidar_type, handle, index);
}

void CacheIndex::ResetIndex(LidarDevice *lidar) {
  uint64_t key = 0;
  int8_t ret = GenerateIndexKey(lidar->lidar_type, lidar->handle, key);
  if (ret != 0) {
    printf("Reset index failed, can not generate index key, lidar type:%u, handle:%u.\n", lidar->lidar_type, lidar->handle);
    return;
  }

  std::lock_guard<std::mutex> lock(index_mutex_);
  for (size_t i = 0; i < kMaxSourceLidar; ++i) {
    if (slots_[i].used && slots_[i].key == key) {
      slots_[i].used = false;
      slots_[i].key = 0;
      return;
    }
  }
}

void CacheIndex::Clear() {
  std::lock_guard<std::mutex> lock(index_mutex_);
  slots_.fill(IndexSlot{});
}

} // namespace
