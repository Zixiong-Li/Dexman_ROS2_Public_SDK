// Diana C API 直连测试：连到控制器并接收状态推送。不接入 ROS。
// usage: diana_api_test [ip] [period_ms]
//
// SDK 回调约束（onError / onState）：
//   只拷贝到本地缓冲；禁止 print、sleep、调任何 SDK（含 formatError）。
//   StrRobotStateInfo * 只在回调期间有效，必须 memcpy。

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>

#include "DianaAPI.h"

namespace
{

using SteadyClock = std::chrono::steady_clock;

constexpr int kDefaultPushPeriodMs = 10;  // setPushPeriod 单位是 ms；10 ms = 100 Hz
constexpr int kFirstStateTimeoutS = 5;

// 错误回调只存最近一次；count 为累计次数。
struct StoredError
{
  int code{0};
  char ip[32]{};
  int64_t stamp_ns{0};
  uint64_t count{0};
  bool valid{false};
};

// 状态回调只保留最新一帧（覆盖写），不在回调里堆积。
struct StoredState
{
  StrRobotStateInfo info{};
  char ip[32]{};
  int64_t stamp_ns{0};
  uint64_t count{0};
  bool valid{false};
};

std::mutex g_error_mutex;
StoredError g_error;

std::mutex g_state_mutex;  // 与 SDK 调用无关的 snapshot 锁
StoredState g_state;

std::atomic<bool> g_running{true};

int64_t nowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           SteadyClock::now().time_since_epoch())
    .count();
}

void copyIp(char * dst, size_t dst_size, const char * ip)
{
  if (dst == nullptr || dst_size == 0) {
    return;
  }
  std::snprintf(dst, dst_size, "%s", ip ? ip : "");
}

void onError(int e, const char * ip)
{
  const int64_t stamp = nowNs();
  std::lock_guard<std::mutex> lock(g_error_mutex);
  g_error.code = e;
  copyIp(g_error.ip, sizeof(g_error.ip), ip);
  g_error.stamp_ns = stamp;
  ++g_error.count;
  g_error.valid = true;
}

void onState(StrRobotStateInfo * info, const char * ip)
{
  if (info == nullptr) {
    return;
  }
  const int64_t stamp = nowNs();
  std::lock_guard<std::mutex> lock(g_state_mutex);
  std::memcpy(&g_state.info, info, sizeof(*info));
  copyIp(g_state.ip, sizeof(g_state.ip), ip);
  g_state.stamp_ns = stamp;
  ++g_state.count;
  g_state.valid = true;
}

StoredError lastError()
{
  std::lock_guard<std::mutex> lock(g_error_mutex);
  return g_error;
}

StoredState lastState()
{
  std::lock_guard<std::mutex> lock(g_state_mutex);
  return g_state;
}

// 信号处理里只置位；destroySrv 放到主线程。
void onSigInt(int)
{
  g_running.store(false, std::memory_order_relaxed);
}

}  // namespace

int main(int argc, char ** argv)
{
  const char * ip = argc > 1 ? argv[1] : "192.168.20.3";
  const int period_ms = argc > 2 ? std::atoi(argv[2]) : kDefaultPushPeriodMs;
  if (period_ms <= 0) {
    std::fprintf(stderr, "usage: diana_api_test [ip] [period_ms]\n");
    return 2;
  }

  std::signal(SIGINT, onSigInt);
  std::signal(SIGTERM, onSigInt);

  srv_net_st netinfo{};
  initSrvNetInfo(&netinfo);
  std::snprintf(netinfo.SrvIp, sizeof(netinfo.SrvIp), "%s", ip);

  // initSrv 成功返回 0（与多数 API 的 >= 0 不同）；失败时尚未建连，不要 destroySrv。
  const int init_ret = initSrv(&onError, &onState, &netinfo);
  if (init_ret != 0) {
    std::fprintf(stderr, "initSrv(%s) failed: %d\n", ip, init_ret);
    return 1;
  }

  // 未设周期时控制器默认推送较慢；失败则连接无效，必须 destroySrv。
  const int period_ret = setPushPeriod(period_ms, ip);
  if (period_ret < 0) {
    std::fprintf(stderr, "setPushPeriod(%d) failed: %d\n", period_ms, period_ret);
    destroySrv(ip);
    return 1;
  }

  std::printf("connected %s  setPushPeriod=%d ms  waiting for first onState\n", ip, period_ms);

  // initSrv 成功不等于已经收到状态；等第一帧 onState 确认推送通道可用。
  const auto deadline = SteadyClock::now() + std::chrono::seconds(kFirstStateTimeoutS);
  StoredState state;
  while (g_running.load(std::memory_order_relaxed)) {
    state = lastState();
    if (state.valid) {
      break;
    }
    if (SteadyClock::now() >= deadline) {
      std::fprintf(stderr, "no onState within %d s, disconnecting\n", kFirstStateTimeoutS);
      destroySrv(ip);
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  if (!state.valid) {
    destroySrv(ip);
    return 1;
  }

  std::printf("first onState stored  count=%llu  Ctrl+C to disconnect\n",
              static_cast<unsigned long long>(state.count));

  bool run_once = true;

  // 后续 API 测试接在这里。Ctrl+C 后主线程再 destroySrv。
  while (g_running.load(std::memory_order_relaxed)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (!run_once) {
      continue;
    }
    run_once = false;
    // TODO: TEST API

    double dblFrameMatrix[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double dblForceDir[3] = {1, 0, 0};
    double dblForceValue = 0.01;
    double dblMaxVel = 0.1;
    double dblMaxOffset = 0.2;

    enterForceMode(1, dblFrameMatrix, dblForceDir, dblForceValue, dblMaxVel, dblMaxOffset);
    // END: TEST API
    
  }

  // TODO: TEST END PROCESS
  leaveForceMode(0);
  // END: TEST END PROCESS
  sleep (1);  // 等待最后一帧 onState 回调，避免 destroySrv 后回调里访问已释放的内存。
  state = lastState();
  const StoredError err = lastError();
  destroySrv(ip);

  std::printf(
    "disconnected  states=%llu  errors=%llu  last_error=%d\n",
    static_cast<unsigned long long>(state.count),
    static_cast<unsigned long long>(err.count), err.valid ? err.code : 0);
  return 0;
}
