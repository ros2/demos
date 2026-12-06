// Copyright 2015 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PENDULUM_CONTROL__RTT_EXECUTOR_HPP_
#define PENDULUM_CONTROL__RTT_EXECUTOR_HPP_

#include <sys/resource.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <limits>

#include "rclcpp/executor.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/utilities.hpp"

#include "pendulum_msgs/msg/rttest_results.hpp"

namespace pendulum_control
{

/// Real-time performance statistics accumulated by the RttExecutor.
struct RttResults
{
  /// Number of loop iterations recorded.
  size_t samples = 0;
  /// Wakeup latency of the most recent iteration, in nanoseconds.
  int64_t last_latency = 0;
  /// Minimum wakeup latency, in nanoseconds.
  int64_t min_latency = std::numeric_limits<int64_t>::max();
  /// Maximum wakeup latency, in nanoseconds.
  int64_t max_latency = std::numeric_limits<int64_t>::min();
  /// Mean wakeup latency, in nanoseconds.
  double mean_latency = 0.0;
  /// Sum of squared differences from the mean (Welford's algorithm).
  double latency_m2 = 0.0;
  /// Minor pagefaults on the executor thread since spinning started.
  uint64_t minor_pagefaults = 0;
  /// Major pagefaults on the executor thread since spinning started.
  uint64_t major_pagefaults = 0;

  /// Population standard deviation of the wakeup latency.
  double latency_stddev() const
  {
    return samples > 0 ? std::sqrt(latency_m2 / static_cast<double>(samples)) : 0.0;
  }
};

/// Instrumented executor that runs spin_some at a fixed period and measures wakeup latency.
/**
 * Each iteration sleeps until an absolute deadline, records how late the wakeup was, does all
 * available work, and records the pagefaults incurred on this thread.
 * Statistics are accumulated incrementally, so no memory is allocated while spinning.
 */
class RttExecutor : public rclcpp::Executor
{
public:
  /// Constructor.
  /**
   * \param[in] iterations Number of iterations to run; 0 runs until rclcpp is shut down.
   * \param[in] period Time between iterations.
   * \param[in] options Options passed to rclcpp::Executor.
   */
  explicit RttExecutor(
    size_t iterations,
    std::chrono::nanoseconds period = std::chrono::milliseconds(1),
    const rclcpp::ExecutorOptions & options = rclcpp::ExecutorOptions())
  : rclcpp::Executor(options), iterations_(iterations), period_(period)
  {
  }

  /// Default destructor.
  virtual ~RttExecutor() {}

  /// Return true if the executor is currently spinning.
  // \return True if rclcpp is running and if the "running" boolean is set to true.
  bool is_running() const
  {
    return rclcpp::ok() && running_;
  }

  /// Return the statistics accumulated so far.
  const RttResults & get_results() const
  {
    return results_;
  }

  /// Fill in an RttestResults message with data from the executor.
  /**
   * The RttestResults message contains the latest latency, mean latency
   * over time, the minimum and maximum seen latencies, the number of
   * major and minor pagefaults, and the current time.
   */
  // \param[out] msg The message to fill out.
  // \return False if no statistics are available yet.
  bool set_rtt_results_message(pendulum_msgs::msg::RttestResults & msg) const
  {
    if (results_.samples == 0) {
      return false;
    }
    // Wakeups use an absolute deadline, so latencies are never negative.
    msg.cur_latency = static_cast<uint64_t>(results_.last_latency);
    msg.mean_latency = results_.mean_latency;
    msg.min_latency = static_cast<uint64_t>(results_.min_latency);
    msg.max_latency = static_cast<uint64_t>(results_.max_latency);
    msg.minor_pagefaults = results_.minor_pagefaults;
    msg.major_pagefaults = results_.major_pagefaults;
    timespec curtime;
    clock_gettime(CLOCK_MONOTONIC, &curtime);
    msg.stamp.sec = static_cast<int32_t>(curtime.tv_sec);
    msg.stamp.nanosec = static_cast<uint32_t>(curtime.tv_nsec);

    return true;
  }

  /// Run spin_some once per period until the iteration count is reached or rclcpp shuts down.
  void spin() override
  {
    rusage usage;
    getrusage(RUSAGE_THREAD, &usage);
    const uint64_t initial_minflt = static_cast<uint64_t>(usage.ru_minflt);
    const uint64_t initial_majflt = static_cast<uint64_t>(usage.ru_majflt);
    printf("Initial major pagefaults: %lu\n", initial_majflt);
    printf("Initial minor pagefaults: %lu\n", initial_minflt);

    const int64_t start_ns = monotonic_now_ns();
    running_ = true;
    for (size_t i = 0; (iterations_ == 0 || i < iterations_) && rclcpp::ok(); ++i) {
      const int64_t deadline_ns = start_ns + static_cast<int64_t>(i) * period_.count();
      const timespec deadline = to_timespec(deadline_ns);
      // A signal interrupts the sleep.  Stop if it was a request to shut down; otherwise resume
      // the sleep, so that the wakeup is never early.
      int ret;
      do {
        ret = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr);
      } while (ret == EINTR && rclcpp::ok());
      if (ret != 0) {
        break;
      }
      const int64_t latency = monotonic_now_ns() - deadline_ns;

      // Single-threaded spin_some: do as much work as we have available.
      spin_some();

      getrusage(RUSAGE_THREAD, &usage);
      results_.minor_pagefaults = static_cast<uint64_t>(usage.ru_minflt) - initial_minflt;
      results_.major_pagefaults = static_cast<uint64_t>(usage.ru_majflt) - initial_majflt;
      record_latency(latency);
    }
    running_ = false;

    print_results();
  }

private:
  static int64_t monotonic_now_ns()
  {
    timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return static_cast<int64_t>(now.tv_sec) * 1000000000 + now.tv_nsec;
  }

  static timespec to_timespec(int64_t ns)
  {
    timespec t;
    t.tv_sec = static_cast<time_t>(ns / 1000000000);
    t.tv_nsec = static_cast<long>(ns % 1000000000);  // NOLINT for C type long
    return t;
  }

  void record_latency(int64_t latency)
  {
    results_.last_latency = latency;
    if (latency < results_.min_latency) {
      results_.min_latency = latency;
    }
    if (latency > results_.max_latency) {
      results_.max_latency = latency;
    }
    ++results_.samples;
    const double delta = static_cast<double>(latency) - results_.mean_latency;
    results_.mean_latency += delta / static_cast<double>(results_.samples);
    results_.latency_m2 += delta * (static_cast<double>(latency) - results_.mean_latency);
  }

  void print_results() const
  {
    if (results_.samples == 0) {
      printf("No real-time statistics were recorded.\n");
      return;
    }
    printf(
      "Real-time statistics:\n"
      "  - Minor pagefaults: %lu\n"
      "  - Major pagefaults: %lu\n"
      "  Latency (time after deadline was missed):\n"
      "    - Min: %ld ns\n"
      "    - Max: %ld ns\n"
      "    - Mean: %f ns\n"
      "    - Standard deviation: %f\n\n",
      results_.minor_pagefaults,
      results_.major_pagefaults,
      results_.min_latency,
      results_.max_latency,
      results_.mean_latency,
      results_.latency_stddev());
  }

  size_t iterations_;
  std::chrono::nanoseconds period_;
  RttResults results_;
  bool running_{false};

  RCLCPP_DISABLE_COPY(RttExecutor)
};

}  // namespace pendulum_control

#endif  // PENDULUM_CONTROL__RTT_EXECUTOR_HPP_
