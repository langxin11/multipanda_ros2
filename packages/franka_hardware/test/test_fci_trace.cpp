// Copyright 2026 multipanda_ros2 contributors
// SPDX-License-Identifier: Apache-2.0
// Offline only: no franka::Robot, network, or controller.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <string>
#include "fci_trace.hpp"
using namespace franka_hardware;
int main(int argc, char** argv) {
  assert(argc == 3);
  trace_detail::Ring<2> r;
  trace_detail::Frame f{};
  assert(r.push(f));
  f.seq = 1;
  assert(r.push(f));
  f.seq = 2;
  assert(!r.push(f));
  assert(r.pop(f) && f.seq == 0);
  f.seq = 2;
  assert(r.push(f));
  assert(r.pop(f) && f.seq == 1);
  assert(r.pop(f) && f.seq == 2);
  assert(!r.pop(f));
  unsetenv("PANDA_FCI_TRACE_DIR");
  assert(!FciTrace::open("offline"));
  setenv("PANDA_FCI_TRACE_DIR", "", 1);
  assert(!FciTrace::open("offline"));
  setenv("PANDA_FCI_TRACE_DIR", "relative", 1);
  assert(!FciTrace::open("offline"));
  setenv("PANDA_FCI_TRACE_DIR", (std::string(argv[1]) + "/missing").c_str(), 1);
  assert(!FciTrace::open("offline"));
  setenv("PANDA_FCI_TRACE_DIR", argv[1], 1);
  auto tr = FciTrace::open("offline");
  assert(tr);
  if (std::string(argv[2]) == "empty")
    return 0;
  const std::string mode = argv[2];
  const bool gap = mode == "gap", stress = mode == "stress";
  const unsigned n = stress ? 250000 : 2500;
  franka::RobotState s{};
  trace_detail::Joints u{};
  for (unsigned epoch = 1; epoch <= 2; ++epoch) {
    for (unsigned i = 0; i < n; ++i) {
      s.time = franka::Duration(epoch * 1000000 + i + (gap && i >= 100));
      s.q[0] = i;
      s.tau_J_d[2] = -2;
      s.control_command_success_rate = 0.99;
      u[3] = 4;
      tr->sample(s, franka::Duration(i == 0 ? 0 : (gap && i == 100 ? 2 : 1)),
                 trace_detail::now_ns(), epoch, i == 5 ? 5 : i + 1, 0, u, i == n - 1);
    }
  }
}
