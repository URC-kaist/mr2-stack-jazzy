// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <limits>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace mr2_lite_control {
constexpr size_t capacity = 16;  // Each ros2_control system has its own channel.
using Sample = std::array<double, 3>; // Position, velocity, effort.
using Measurements = std::array<Sample, capacity>;
using Targets = std::array<double, capacity>;

// One writer per direction. Only publish a complete snapshot, never wait for
// another process in the control loop. A late writer skips a tick.
template<class T>
struct Mailbox {
  std::atomic_flag busy = ATOMIC_FLAG_INIT;
  T value{};
  int64_t timestamp = 0;

  static int64_t now() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
  }
  void write(const T &sample) {
    if (busy.test_and_set(std::memory_order_acquire)) return;
    value = sample;
    timestamp = now();
    busy.clear(std::memory_order_release);
  }
  bool read(T &sample) {
    if (busy.test_and_set(std::memory_order_acquire)) return false;
    const bool fresh = timestamp && now() - timestamp < 250000000;
    if (fresh) sample = value;
    busy.clear(std::memory_order_release);
    return fresh;
  }
};

struct Channel {
  Mailbox<Measurements> measured;
  Mailbox<Targets> commands;

  static auto open_file(const std::string &path, bool create) {
    const int flags = O_CLOEXEC | O_NOFOLLOW | O_RDWR | (create ? O_CREAT | O_EXCL : 0);
    const int fd = open(path.c_str(), flags, 0600);
    if (fd < 0) throw std::system_error(errno, std::generic_category(), path);
    struct stat info {};
    if ((create && ftruncate(fd, sizeof(Channel))) || fstat(fd, &info) ||
        !S_ISREG(info.st_mode) || info.st_size != sizeof(Channel)) {
      close(fd);
      throw std::runtime_error("Invalid Lite shared channel: " + path);
    }
    void *mem = mmap(nullptr, sizeof(Channel), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (mem == MAP_FAILED) throw std::system_error(errno, std::generic_category(), path);
    if (create) new (mem) Channel{};
    return std::shared_ptr<Channel>(static_cast<Channel *>(mem),
                                  [](Channel *p) { munmap(p, sizeof(Channel)); });
  }
};
}  // namespace mr2_lite_control
