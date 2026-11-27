#pragma once

#include <atomic>
#include <mutex>
#include <vector>

#include "diana_bringup/diana_sdk.hpp"

namespace diana_bringup
{

class SampleRecorder
{
public:
  void start()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    buffer_.clear();
    buffer_.reserve(50000);
    enabled_.store(true, std::memory_order_relaxed);
  }

  void stop() { enabled_.store(false, std::memory_order_relaxed); }

  bool enabled() const { return enabled_.load(std::memory_order_relaxed); }

  void push(const RobotSnapshot & snap)
  {
    if (!enabled_.load(std::memory_order_relaxed) || !snap.valid) {
      return;
    }
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
      return;
    }
    if (buffer_.size() < kMaxSamples) {
      buffer_.push_back(snap);
    }
  }

  std::vector<RobotSnapshot> take()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_.store(false, std::memory_order_relaxed);
    return std::move(buffer_);
  }

private:
  static constexpr size_t kMaxSamples = 200000;
  std::mutex mutex_;
  std::vector<RobotSnapshot> buffer_;
  std::atomic<bool> enabled_{false};
};

}  // namespace diana_bringup
