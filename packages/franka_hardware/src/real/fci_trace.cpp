// Copyright 2026 multipanda_ros2 contributors
// SPDX-License-Identifier: Apache-2.0

#include "fci_trace.hpp"

#include <pthread.h>
#include <unistd.h>
#include <cstdlib>

namespace franka_hardware {
void FciTrace::consume() noexcept {
  sched_param p{};
  bool ok = pthread_setschedparam(pthread_self(), SCHED_OTHER, &p) == 0;
  if (ok)
    ok = std::fwrite("FCITR001", 1, 8, file_) == 8;
  Frame f{};
  U64 written = 0;
  while (ok) {
    const bool done = done_.load(std::memory_order_acquire);
    if (ring_.pop(f)) {
      ok = std::fwrite(&f, sizeof f, 1, file_) == 1;
      if (ok)
        ++written;
    } else if (done)
      break;
    else
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  if (ok) {
    const U64 footer[] = {next_, written, dropped_};
    ok = written + dropped_ == next_ && std::fwrite(footer, sizeof footer, 1, file_) == 1;
  }
  if (ok)
    ok = std::fflush(file_) == 0 && std::ferror(file_) == 0 && ::fsync(fileno(file_)) == 0;
  if (std::fclose(file_) != 0)
    ok = false;
  if (ok && written == 0 && dropped_ == 0) {
    ::unlink(path_.c_str());
    return;
  }
  if (!ok || ::link(path_.c_str(), final_.c_str()) != 0) {
    std::fprintf(stderr, "FCI trace INCOMPLETE: %s\n", path_.c_str());
  } else {
    ::unlink(path_.c_str());
    std::fprintf(stderr, "FCI trace %s: %llu frames, %llu dropped\n", final_.c_str(),
                 (unsigned long long)written, (unsigned long long)dropped_);
  }
}

std::unique_ptr<FciTrace> FciTrace::open(const std::string& ip) noexcept {
  const char* dir = std::getenv("PANDA_FCI_TRACE_DIR");
  if (!dir || !*dir)
    return {};
  if (*dir != '/') {
    std::fprintf(stderr, "PANDA_FCI_TRACE_DIR requires an absolute path, recording disabled\n");
    return {};
  }
  try {
    auto tr = std::unique_ptr<FciTrace>(new FciTrace);
    std::string arm = ip;
    for (auto& c : arm)
      if (c < '0' || c > '9')
        c = '_';
    tr->path_ = std::string(dir) + "/arm_" + arm + "_XXXXXX.part";
    int fd = ::mkstemps(tr->path_.data(), 5);
    if (fd >= 0) {
      tr->file_ = ::fdopen(fd, "wb");
      if (tr->file_) {
        tr->final_ = tr->path_.substr(0, tr->path_.size() - 5) + ".bin";
        auto* raw = tr.get();
        tr->writer_ = std::thread([raw] { raw->consume(); });
        std::fprintf(stderr, "FCI trace enabled: %s\n", tr->path_.c_str());
        return tr;
      }
      ::close(fd);
      ::unlink(tr->path_.c_str());
    }
  } catch (...) {
  }
  std::fprintf(stderr, "FCI trace unavailable, recording disabled\n");
  return {};
}
FciTrace::~FciTrace() {
  if (writer_.joinable()) {
    done_.store(true, std::memory_order_release);
    writer_.join();
  } else if (file_) {
    std::fclose(file_);
    ::unlink(path_.c_str());
  }
}

}  // namespace franka_hardware
