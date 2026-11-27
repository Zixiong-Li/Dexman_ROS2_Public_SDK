#include "diana_bringup/dynamics_recorder.hpp"

#include <algorithm>
#include <thread>

namespace diana_bringup
{

DynamicsRecorder::DynamicsRecorder()
{
  for (auto & value : command_position_) {
    value.store(0.0, std::memory_order_relaxed);
  }
}

void DynamicsRecorder::start(size_t capacity)
{
  stop();
  buffer_.clear();
  buffer_.resize(capacity);
  write_index_.store(0, std::memory_order_relaxed);
  dropped_.store(0, std::memory_order_relaxed);
  enabled_.store(true, std::memory_order_release);
}

void DynamicsRecorder::stop()
{
  enabled_.store(false, std::memory_order_release);
  while (active_writers_.load(std::memory_order_acquire) != 0) {
    std::this_thread::yield();
  }
}

bool DynamicsRecorder::enabled() const
{
  return enabled_.load(std::memory_order_acquire);
}

void DynamicsRecorder::setCommand(
  const std::array<double, kJointCount> & position, int64_t stamp_ns)
{
  command_generation_.fetch_add(1, std::memory_order_acq_rel);
  for (size_t i = 0; i < position.size(); ++i) {
    command_position_[i].store(position[i], std::memory_order_relaxed);
  }
  command_stamp_ns_.store(stamp_ns, std::memory_order_relaxed);
  command_generation_.fetch_add(1, std::memory_order_release);
}

void DynamicsRecorder::push(const RobotSnapshot & snapshot)
{
  if (!snapshot.valid || !enabled_.load(std::memory_order_acquire)) {
    return;
  }
  active_writers_.fetch_add(1, std::memory_order_acq_rel);
  if (!enabled_.load(std::memory_order_acquire)) {
    active_writers_.fetch_sub(1, std::memory_order_release);
    return;
  }

  const size_t index = write_index_.fetch_add(1, std::memory_order_relaxed);
  if (index >= buffer_.size()) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    active_writers_.fetch_sub(1, std::memory_order_release);
    return;
  }

  DynamicsSample & sample = buffer_[index];
  sample.sequence = static_cast<uint64_t>(index);
  sample.measured = snapshot;
  for (;; ) {
    const uint64_t before = command_generation_.load(std::memory_order_acquire);
    if ((before & 1U) != 0U) {
      continue;
    }
    for (size_t i = 0; i < sample.commanded_position.size(); ++i) {
      sample.commanded_position[i] = command_position_[i].load(std::memory_order_relaxed);
    }
    sample.command_stamp_ns = command_stamp_ns_.load(std::memory_order_relaxed);
    const uint64_t after = command_generation_.load(std::memory_order_acquire);
    if (before == after) {
      break;
    }
  }
  active_writers_.fetch_sub(1, std::memory_order_release);
}

std::vector<DynamicsSample> DynamicsRecorder::take()
{
  stop();
  const size_t count = std::min(write_index_.load(std::memory_order_relaxed), buffer_.size());
  buffer_.resize(count);
  return std::move(buffer_);
}

size_t DynamicsRecorder::sampleCount() const
{
  return std::min(write_index_.load(std::memory_order_relaxed), buffer_.size());
}

size_t DynamicsRecorder::droppedSamples() const
{
  return dropped_.load(std::memory_order_relaxed);
}

}  // namespace diana_bringup
