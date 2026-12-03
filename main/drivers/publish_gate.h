#pragma once

#include <cstdint>

// The clock is monotonic milliseconds since boot.
class PublishGate {
public:
  bool allow(int64_t now_ms)
  {
    if (now_ms - last_ms_ < kIntervalMs) {
      return false;
    }
    last_ms_ = now_ms;
    return true;
  }

private:
  static constexpr int64_t kIntervalMs = 30000;
  int64_t last_ms_ = -kIntervalMs;
};
