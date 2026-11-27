#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "diana_bringup/diana_sdk.hpp"

namespace diana_bringup
{

struct DynamicsSample
{
  uint64_t sequence{0};
  RobotSnapshot measured{};
  std::array<double, kJointCount> commanded_position{};
  int64_t command_stamp_ns{0};
};

class DynamicsRecorder
{
public:
  DynamicsRecorder();

  void start(size_t capacity);
  void stop();
  bool enabled() const;
  void setCommand(const std::array<double, kJointCount> & position, int64_t stamp_ns);
  void push(const RobotSnapshot & snapshot);
  std::vector<DynamicsSample> take();
  size_t sampleCount() const;
  size_t droppedSamples() const;

private:
  std::vector<DynamicsSample> buffer_;
  std::atomic<size_t> write_index_{0};
  std::atomic<size_t> dropped_{0};
  std::atomic<uint32_t> active_writers_{0};
  std::atomic<bool> enabled_{false};
  std::atomic<uint64_t> command_generation_{0};
  std::array<std::atomic<double>, kJointCount> command_position_{};
  std::atomic<int64_t> command_stamp_ns_{0};
};

}  // namespace diana_bringup
