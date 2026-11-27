#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

#include "DianaAPI.h"

namespace
{

using SteadyClock = std::chrono::steady_clock;

constexpr size_t kMaxSamples = 200000;

std::atomic<size_t> g_count{0};
int64_t g_ns[kMaxSamples];

int64_t nowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           SteadyClock::now().time_since_epoch())
    .count();
}

void onError(int e, const char * ip)
{
  std::fprintf(stderr, "sdk error %d ip=%s\n", e, ip ? ip : "");
}

void onState(StrRobotStateInfo *, const char *)
{
  const size_t i = g_count.fetch_add(1, std::memory_order_relaxed);
  if (i < kMaxSamples) {
    g_ns[i] = nowNs();
  }
}

double percentile(std::vector<double> sorted, double p)
{
  if (sorted.empty()) {
    return 0.0;
  }
  const double idx = p * static_cast<double>(sorted.size() - 1);
  const size_t lo = static_cast<size_t>(idx);
  const size_t hi = std::min(lo + 1, sorted.size() - 1);
  const double frac = idx - static_cast<double>(lo);
  return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

void printStats(const char * title, const std::vector<double> & dt_ms)
{
  if (dt_ms.empty()) {
    std::printf("%s: no samples\n", title);
    return;
  }
  std::vector<double> sorted = dt_ms;
  std::sort(sorted.begin(), sorted.end());
  const double sum = std::accumulate(sorted.begin(), sorted.end(), 0.0);
  const double mean = sum / static_cast<double>(sorted.size());
  double var = 0.0;
  for (double v : sorted) {
    const double d = v - mean;
    var += d * d;
  }
  var /= static_cast<double>(sorted.size());
  const double hz = mean > 0.0 ? 1000.0 / mean : 0.0;

  std::printf(
    "%s: n=%zu  mean=%.2f ms (%.1f Hz)  min=%.2f  p50=%.2f  p95=%.2f  p99=%.2f  max=%.2f  stdev=%.2f\n",
    title, sorted.size(), mean, hz, sorted.front(), percentile(sorted, 0.50),
    percentile(sorted, 0.95), percentile(sorted, 0.99), sorted.back(), std::sqrt(var));

  const struct
  {
    double lo;
    double hi;
    const char * label;
  } buckets[] = {
    {0.0, 5.0, "<5 ms"},     {5.0, 8.0, "5-8 ms"},     {8.0, 12.0, "8-12 ms"},
    {12.0, 16.0, "12-16 ms"}, {16.0, 20.0, "16-20 ms"}, {20.0, 30.0, "20-30 ms"},
    {30.0, 1e9, ">30 ms"},
  };
  for (const auto & b : buckets) {
    size_t n = 0;
    for (double v : sorted) {
      if (v >= b.lo && v < b.hi) {
        ++n;
      }
    }
    const double pct = 100.0 * static_cast<double>(n) / static_cast<double>(sorted.size());
    std::printf("  %-8s %6zu  (%5.1f%%)\n", b.label, n, pct);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  const char * ip = argc > 1 ? argv[1] : "192.168.11.60";
  const int period_ms = argc > 2 ? std::atoi(argv[2]) : 10;
  const double duration_s = argc > 3 ? std::atof(argv[3]) : 15.0;
  if (period_ms <= 0 || duration_s <= 0.0) {
    std::fprintf(stderr, "usage: push_rate_probe [ip] [period_ms] [duration_s]\n");
    return 2;
  }

  srv_net_st netinfo{};
  initSrvNetInfo(&netinfo);
  std::snprintf(netinfo.SrvIp, sizeof(netinfo.SrvIp), "%s", ip);

  const int init_ret = initSrv(&onError, &onState, &netinfo);
  if (init_ret != 0) {
    std::fprintf(stderr, "initSrv(%s) failed: %d\n", ip, init_ret);
    return 1;
  }

  const int period_ret = setPushPeriod(period_ms, ip);
  if (period_ret < 0) {
    std::fprintf(stderr, "setPushPeriod(%d) failed: %d\n", period_ms, period_ret);
    destroySrv(ip);
    return 1;
  }

  std::printf(
    "connected %s  setPushPeriod=%d ms  sampling %.1f s (onState timestamps only, no ROS)\n",
    ip, period_ms, duration_s);
  std::this_thread::sleep_for(std::chrono::duration<double>(duration_s));

  const size_t n = std::min(g_count.load(std::memory_order_acquire), kMaxSamples);
  destroySrv(ip);

  if (n < 2) {
    std::printf("too few callbacks: %zu\n", n);
    return 1;
  }

  const int64_t t0 = g_ns[0];
  const int64_t t1 = g_ns[n - 1];
  const double span_s = static_cast<double>(t1 - t0) * 1e-9;
  std::printf(
    "callbacks=%zu  span=%.3f s  average=%.1f Hz\n", n, span_s,
    span_s > 0.0 ? static_cast<double>(n - 1) / span_s : 0.0);

  std::vector<double> all_dt;
  all_dt.reserve(n - 1);
  std::vector<double> steady_dt;
  steady_dt.reserve(n - 1);
  for (size_t i = 1; i < n; ++i) {
    const double dt_ms = static_cast<double>(g_ns[i] - g_ns[i - 1]) * 1e-6;
    all_dt.push_back(dt_ms);
    // Drop the first second; setPushPeriod may take a moment to apply.
    if (static_cast<double>(g_ns[i] - t0) * 1e-9 >= 1.0) {
      steady_dt.push_back(dt_ms);
    }
  }
  printStats("all", all_dt);
  printStats("after 1s warmup", steady_dt);

  std::printf("per-second Hz (ros2 topic hz style, 1s windows after warmup):\n");
  size_t start = 0;
  while (start < n && static_cast<double>(g_ns[start] - t0) * 1e-9 < 1.0) {
    ++start;
  }
  int window = 0;
  size_t i = start;
  while (i < n) {
    const int64_t w0 = g_ns[i];
    size_t j = i;
    while (j < n && (g_ns[j] - w0) < 1000000000LL) {
      ++j;
    }
    const size_t count = j - i;
    double min_dt = 1e9;
    double max_dt = 0.0;
    for (size_t k = i + 1; k < j; ++k) {
      const double dt = static_cast<double>(g_ns[k] - g_ns[k - 1]) * 1e-6;
      min_dt = std::min(min_dt, dt);
      max_dt = std::max(max_dt, dt);
    }
    std::printf(
      "  t=%2ds  %3zu Hz  dt_min=%.2f ms  dt_max=%.2f ms\n", window, count, min_dt, max_dt);
    ++window;
    i = j;
  }
  return 0;
}
