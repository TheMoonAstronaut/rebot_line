#pragma once
#include <stdint.h>
#include <math.h>

// A separate bounded move; manual jog arming and ISR limit/lease guards remain owners.
class AxisPositionMove {
 public:
  static constexpr uint32_t MAX_HZ = 854, MAX_PULSES = 128000, TIMEOUT_MS = 180000;
  enum class State : uint8_t { Idle, Moving, Arrived, Aborted };
  bool start(uint32_t id, int64_t current, int64_t target, uint32_t hz,
             uint32_t budget, uint32_t now) {
    if (active() || !id || id <= id_ || !hz || hz > MAX_HZ || !budget || budget > MAX_PULSES ||
        current < -1000000000 || current > 1000000000 || target < -1000000000 || target > 1000000000)
      return false;
    const uint64_t distance = target >= current ? uint64_t(target-current) : uint64_t(current-target);
    if (distance > budget) return false;
    id_ = id; target_ = target; start_ = current; at_ = now; hz_ = hz;
    reverse_ = target < current;
    state_ = distance ? State::Moving : State::Arrived;
    return true;
  }
  void tick(int64_t current, bool high, uint32_t now) {
    if (!active()) return;
    if (now-at_ >= TIMEOUT_MS || (reverse_ ? current > start_ || current < target_
                                                       : current < start_ || current > target_)) {
      cancel(); return;
    }
    if (current == target_ && !high) state_ = State::Arrived;
  }
  void cancel() { if (active()) state_ = State::Aborted; }
  bool active() const { return state_ == State::Moving; }
  State state() const { return state_; }
  uint32_t id() const { return id_; }
  bool reverse() const { return reverse_; }
  uint32_t remaining(int64_t current) const {
    if (!active()) return 0;
    const int64_t n = reverse_ ? current-target_ : target_-current;
    return n > 0 && n <= MAX_PULSES ? uint32_t(n) : 0;
  }
  uint32_t hz(int64_t current, uint32_t now) const {
    if (!remaining(current)) return 0;
    const uint32_t ramp = 20 + uint32_t(uint64_t(now-at_)*800/1000);
    const uint32_t brake = uint32_t(sqrt(1600.0*remaining(current)));
    const uint32_t cap = ramp < brake ? ramp : brake;
    return cap < hz_ ? cap : hz_;
  }
 private:
  State state_ = State::Idle;
  uint32_t id_ = 0, at_ = 0, hz_ = 0;
  int64_t start_ = 0, target_ = 0;
  bool reverse_ = false;
};
