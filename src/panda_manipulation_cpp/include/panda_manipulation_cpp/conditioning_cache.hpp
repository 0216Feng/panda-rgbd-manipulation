#pragma once

#include "panda_manipulation_cpp/conditioning_policy.hpp"
#include <cstring>
#include <list>
#include <mutex>
#include <unordered_map>

namespace panda_manipulation_cpp
{
struct ConditioningCacheStats
{
  std::size_t capacity, entries;
  std::uint64_t hits, computations, evictions, invalid_inputs;
  std::uint64_t parity_checks, parity_failures;
};

class ConditioningMetricCache
{
  using Key = std::vector<std::uint64_t>;
  struct Hash
  {
    std::size_t operator()(const Key & key) const
    {
      std::size_t hash = 0;
      for (const auto bits : key) {
        hash ^= std::hash<std::uint64_t>{}(bits) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
      }
      return hash;
    }
  };
  struct Entry
  {
    ConditioningMetrics metrics;
    std::list<Key>::iterator age;
  };

public:
  ConditioningMetricCache(std::size_t capacity, std::size_t dimension, std::size_t verification_stride = 256)
  : capacity_(capacity), dimension_(dimension), verification_stride_(verification_stride)
  {
    if (capacity > 32768 || dimension == 0 || dimension > 32 ||
        verification_stride == 0 || verification_stride > 1024) {
      throw std::invalid_argument("conditioning cache capacity/dimension exceeds bounds");
    }
  }

  bool enabled() const {return capacity_ != 0;}

  template<class Compute>
  ConditioningMetrics compute_uncached(Compute compute)
  {
    ++computations_;
    return compute();
  }

  template<class Compute>
  ConditioningMetrics get_or_compute(const std::vector<double> & positions, Compute compute)
  {
    Key key;
    if (parity_failures_.load() != 0) {
      ++invalid_inputs_;
      return {};
    }
    if (positions.size() != dimension_) {
      ++invalid_inputs_;
      return {};
    }
    key.reserve(dimension_);
    for (const auto value : positions) {
      if (!std::isfinite(value)) {
        ++invalid_inputs_;
        return {};
      }
      static_assert(sizeof(value) == sizeof(std::uint64_t), "cache requires 64-bit doubles");
      std::uint64_t bits;
      std::memcpy(&bits, &value, sizeof(bits));
      key.push_back(bits);
    }
    ConditioningMetrics hit_metrics;
    std::uint64_t hit_number = 0;
    if (capacity_ != 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      auto found = entries_.find(key);
      if (found != entries_.end()) {
        ages_.splice(ages_.begin(), ages_, found->second.age);
        hit_number = ++hits_;
        hit_metrics = found->second.metrics;
      }
    }
    if (hit_number != 0) {
      if (hit_number % verification_stride_ == 0) {
        ++parity_checks_;
        const auto fresh = compute();
        if (!fresh.finite || fresh.sigma_min != hit_metrics.sigma_min ||
            fresh.condition != hit_metrics.condition || fresh.joint_margin != hit_metrics.joint_margin ||
            fresh.density != hit_metrics.density) {
          ++parity_failures_;
          return {};
        }
      }
      return hit_metrics;
    }
    // Expensive evaluation stays outside the lock; concurrent misses may compute twice.
    const auto metrics = compute_uncached(compute);
    if (capacity_ == 0 || !metrics.finite || !std::isfinite(metrics.sigma_min) ||
        !std::isfinite(metrics.condition) || !std::isfinite(metrics.joint_margin) ||
        !std::isfinite(metrics.density)) {
      return metrics;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (entries_.find(key) != entries_.end()) {return metrics;}
    if (entries_.size() == capacity_) {
      entries_.erase(ages_.back());
      ages_.pop_back();
      ++evictions_;
    }
    ages_.push_front(key);
    try {
      entries_.emplace(std::move(key), Entry{metrics, ages_.begin()});
    } catch (...) {
      ages_.pop_front();
      throw;
    }
    return metrics;
  }

  ConditioningCacheStats stats() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {capacity_, entries_.size(), hits_.load(), computations_.load(),
      evictions_.load(), invalid_inputs_.load(), parity_checks_.load(), parity_failures_.load()};
  }

private:
  const std::size_t capacity_, dimension_, verification_stride_;
  mutable std::mutex mutex_;
  std::list<Key> ages_;
  std::unordered_map<Key, Entry, Hash> entries_;
  std::atomic<std::uint64_t> hits_{0}, computations_{0}, evictions_{0}, invalid_inputs_{0};
  std::atomic<std::uint64_t> parity_checks_{0}, parity_failures_{0};
};
}  // namespace panda_manipulation_cpp
