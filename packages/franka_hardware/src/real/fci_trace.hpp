// Copyright 2026 multipanda_ros2 contributors
// SPDX-License-Identifier: Apache-2.0

// Optional read-only trace for libfranka 0.9.2. Linux x86-64, little endian,
// C++17.
#pragma once
#include <franka/robot_state.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>

namespace franka_hardware {
namespace trace_detail {
using U64 = std::uint64_t;
using Joints = std::array<double, 7>;
// FCITR001 file layout. Keep in sync with scripts/check_fci_trace.py.
struct Frame {
  U64 epoch, seq, robot_ms, period_ms, entry_ns, write_seq, write_ns;
  U64 mode, errors, contact, collision, finished;
  double success, mass;
  Joints q, dq, tau_j, tau_j_d, dtau_j, theta, dtheta, tau_ext, u_callback;
};
static_assert(sizeof(Frame) == 77 * 8 && std::is_trivially_copyable_v<Frame>);
static_assert(std::atomic<U64>::is_always_lock_free);
static_assert(std::atomic<bool>::is_always_lock_free);
inline U64 now_ns() noexcept {
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}
template <size_t N>
inline bool any(const std::array<double, N>& v) noexcept {
  for (double x : v)
    if (x != 0.0)
      return true;
  return false;
}
// One producer (FCI) and one consumer (file writer) per Robot. Never overwrite
// unread data.
template <size_t N>
class Ring {
  static_assert(N > 1 && (N & (N - 1)) == 0);
  alignas(64) std::atomic<U64> head_{0};
  alignas(64) std::atomic<U64> tail_{0};
  alignas(64) std::array<Frame, N> frames_{};

 public:
  bool push(const Frame& f) noexcept {
    auto h = head_.load(std::memory_order_relaxed);
    if (h - tail_.load(std::memory_order_acquire) >= N)
      return false;
    frames_[h & (N - 1)] = f;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  bool pop(Frame& f) noexcept {
    auto t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire))
      return false;
    f = frames_[t & (N - 1)];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }
};
}  // namespace trace_detail

class FciTrace {
  using Frame = trace_detail::Frame;
  using U64 = trace_detail::U64;
  trace_detail::Ring<8192> ring_;
  // The writer reads these only after acquiring done_.
  U64 next_{0};
  U64 dropped_{0};
  std::atomic<bool> done_{false};
  std::string path_, final_;
  FILE* file_{nullptr};
  std::thread writer_;
  FciTrace() = default;
  void consume() noexcept;

 public:
  static std::unique_ptr<FciTrace> open(const std::string& ip) noexcept;
  ~FciTrace();
  // Single producer. The control thread must have joined before destruction.
  void sample(const franka::RobotState& s,
              franka::Duration period,
              U64 entry_ns,
              U64 epoch,
              U64 write_seq,
              U64 write_ns,
              const trace_detail::Joints& u,
              bool finished) noexcept {
    using trace_detail::any;
    const Frame f{epoch,
                  next_++,
                  s.time.toMSec(),
                  period.toMSec(),
                  entry_ns,
                  write_seq,
                  write_ns,
                  static_cast<U64>(s.robot_mode),
                  static_cast<bool>(s.current_errors),
                  any(s.joint_contact) || any(s.cartesian_contact),
                  any(s.joint_collision) || any(s.cartesian_collision),
                  finished,
                  s.control_command_success_rate,
                  s.m_total,
                  s.q,
                  s.dq,
                  s.tau_J,
                  s.tau_J_d,
                  s.dtau_J,
                  s.theta,
                  s.dtheta,
                  s.tau_ext_hat_filtered,
                  u};
    if (!ring_.push(f))
      ++dropped_;
  }
};
}  // namespace franka_hardware
