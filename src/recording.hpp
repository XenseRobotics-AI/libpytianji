#pragma once

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace libpytianji {

// Bounded multi-producer/single-consumer ring. Producers attempt at most four
// reservations: no allocation, lock or waiting on the Python drain thread.
// Contention and capacity loss are both counted; a reserved slot is published
// with release ordering before the consumer can copy it.
template <typename T, std::size_t Capacity> class DiagnosticBuffer {
 public:
  DiagnosticBuffer() noexcept {
    for (std::size_t i = 0; i < Capacity; ++i) values_[i].sequence.store(i);
  }
  bool push(const T &event) noexcept {
    auto position = write_.load(std::memory_order_relaxed);
    for (int attempt = 0; attempt < 4; ++attempt) {
      auto &slot = values_[position % Capacity];
      const auto sequence = slot.sequence.load(std::memory_order_acquire);
      if (sequence == position) {
        if (write_.compare_exchange_weak(position, position + 1, std::memory_order_relaxed)) {
          slot.value = event;
          slot.sequence.store(position + 1, std::memory_order_release);
          return true;
        }
      } else if (sequence < position) {
        break; // full; consumer has not released this slot
      } else {
        position = write_.load(std::memory_order_relaxed);
      }
    }
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  std::vector<T> drain() {
    std::vector<T> result;
    result.reserve(Capacity);
    while (result.size() < Capacity) {
      auto &slot = values_[read_ % Capacity];
      if (slot.sequence.load(std::memory_order_acquire) != read_ + 1) break;
      result.push_back(slot.value);
      slot.sequence.store(read_ + Capacity, std::memory_order_release);
      ++read_;
    }
    return result;
  }
  std::uint64_t dropped() const noexcept { return dropped_.load(); }
 private:
  struct Slot { std::atomic<std::uint64_t> sequence{0}; T value{}; };
  std::array<Slot, Capacity> values_{};
  std::atomic<std::uint64_t> write_{0};
  std::uint64_t read_{0}; // Python drain is the sole consumer
  std::atomic<std::uint64_t> dropped_{0};
};

// Shared by the planner and deterministic offline tests. Both arm source
// generations must advance; repeated reads cannot satisfy the settling gate.
class FeedbackSettling {
 public:
  double position_tolerance{0.01};
  double velocity_tolerance{0.02};
  std::uint64_t duration_ns{100'000'000};
  std::uint64_t max_age_ns{100'000'000};
  unsigned int min_samples{5};

  void reset() noexcept { last_ = {}; since_ = 0; samples_ = 0; }
  bool update(std::uint64_t now, const std::array<std::uint64_t, 2> &sequence,
              const std::array<std::uint64_t, 2> &arrival, bool valid,
              double position_error, double velocity) noexcept {
    const bool fresh = valid && arrival[0] && arrival[1] &&
        now >= arrival[0] && now >= arrival[1] &&
        now - arrival[0] <= max_age_ns && now - arrival[1] <= max_age_ns;
    if (!fresh || !std::isfinite(position_error) || !std::isfinite(velocity) ||
        position_error > position_tolerance || velocity > velocity_tolerance) {
      since_ = 0;
      samples_ = 0;
      last_ = sequence;
      return false;
    }
    if (sequence[0] == last_[0] || sequence[1] == last_[1]) return false;
    last_ = sequence;
    if (!samples_) since_ = now;
    ++samples_;
    return samples_ >= min_samples && now - since_ >= duration_ns;
  }
 private:
  std::array<std::uint64_t, 2> last_{};
  std::uint64_t since_{0};
  unsigned int samples_{0};
};

}  // namespace libpytianji
