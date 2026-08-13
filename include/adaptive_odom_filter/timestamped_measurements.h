#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace adaptive_odom_filter {

using StampNs = std::int64_t;

inline double seconds_between(StampNs newer, StampNs older)
{
  const long double delta = static_cast<long double>(newer) - static_cast<long double>(older);
  return static_cast<double>(delta * 1.0e-9L);
}

struct RosStampParts {
  std::int32_t sec{0};
  std::uint32_t nanosec{0};
};

// Retained on adapter rejections even when a ROS stamp cannot be converted
// into signed nanoseconds.
struct RawStampFields {
  std::int32_t sec{0};
  std::uint32_t nanosec{0};
};

inline RosStampParts split_stamp_ns(StampNs stamp_ns)
{
  constexpr StampNs kBillion = 1'000'000'000LL;
  StampNs sec = stamp_ns / kBillion;
  StampNs remainder = stamp_ns % kBillion;
  if (remainder < 0) {
    --sec;
    remainder += kBillion;
  }
  if (sec < static_cast<StampNs>(std::numeric_limits<std::int32_t>::min()) ||
      sec > static_cast<StampNs>(std::numeric_limits<std::int32_t>::max())) {
    return {};
  }
  return {static_cast<std::int32_t>(sec), static_cast<std::uint32_t>(remainder)};
}

inline bool join_stamp_ns_checked(const RosStampParts &parts, StampNs &stamp_ns)
{
  constexpr StampNs kBillion = 1'000'000'000LL;
  if (parts.nanosec >= static_cast<std::uint32_t>(kBillion)) {
    return false;
  }
  const StampNs sec = static_cast<StampNs>(parts.sec);
  const StampNs nanos = static_cast<StampNs>(parts.nanosec);
  const long double value = static_cast<long double>(sec) * kBillion + nanos;
  if (value < static_cast<long double>(std::numeric_limits<StampNs>::min()) ||
      value > static_cast<long double>(std::numeric_limits<StampNs>::max())) {
    return false;
  }
  stamp_ns = sec * kBillion + nanos;
  return true;
}

inline StampNs join_stamp_ns(const RosStampParts &parts)
{
  StampNs stamp_ns{};
  return join_stamp_ns_checked(parts, stamp_ns) ? stamp_ns : 0;
}

inline bool seconds_to_stamp_ns(double seconds, StampNs &stamp_ns)
{
  if (!std::isfinite(seconds)) {
    return false;
  }
  const long double scaled = static_cast<long double>(seconds) * 1.0e9L;
  if (scaled < static_cast<long double>(std::numeric_limits<StampNs>::min()) ||
      scaled > static_cast<long double>(std::numeric_limits<StampNs>::max())) {
    return false;
  }
  stamp_ns = static_cast<StampNs>(std::llround(scaled));
  return true;
}

struct ImuGyroSample {
  StampNs stamp_ns{0};
  double wz{0.0};
  std::uint64_t sequence{0};
};

class CausalImuGyroHistory {
public:
  void configure(double max_age_s, std::size_t max_count)
  {
    if (!std::isfinite(max_age_s) || max_age_s <= 0.0) {
      max_age_ns_ = 0;
    } else {
      const long double ns = static_cast<long double>(max_age_s) * 1.0e9L;
      max_age_ns_ = ns >= static_cast<long double>(std::numeric_limits<StampNs>::max())
        ? std::numeric_limits<StampNs>::max() : static_cast<StampNs>(std::llround(ns));
    }
    max_count_ = std::max<std::size_t>(1, max_count);
    prune();
  }

  void add(StampNs stamp_ns, double wz, std::uint64_t sequence)
  {
    if (!std::isfinite(wz)) {
      return;
    }
    const ImuGyroSample sample{stamp_ns, wz, sequence};
    const auto less = [](const ImuGyroSample &a, const ImuGyroSample &b) {
      return a.stamp_ns != b.stamp_ns ? a.stamp_ns < b.stamp_ns : a.sequence < b.sequence;
    };
    samples_.insert(std::upper_bound(samples_.begin(), samples_.end(), sample, less), sample);
    prune();
  }

  std::optional<ImuGyroSample> latest_not_later_than(StampNs stamp_ns, double max_age_s) const
  {
    if (!std::isfinite(max_age_s) || max_age_s < 0.0) {
      return std::nullopt;
    }
    const long double age_ns_ld = static_cast<long double>(max_age_s) * 1.0e9L;
    const StampNs age_ns = age_ns_ld >= static_cast<long double>(std::numeric_limits<StampNs>::max())
      ? std::numeric_limits<StampNs>::max() : static_cast<StampNs>(std::llround(age_ns_ld));
    for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
      if (it->stamp_ns > stamp_ns) {
        continue;
      }
      const long double age = static_cast<long double>(stamp_ns) - it->stamp_ns;
      return age >= 0.0L && age <= age_ns ? std::optional<ImuGyroSample>(*it) : std::nullopt;
    }
    return std::nullopt;
  }

  std::size_t size() const { return samples_.size(); }

private:
  void prune()
  {
    while (samples_.size() > max_count_) {
      samples_.pop_front();
    }
    if (samples_.empty() || max_age_ns_ <= 0) {
      return;
    }
    const StampNs newest = samples_.back().stamp_ns;
    while (!samples_.empty() &&
           static_cast<long double>(newest) - samples_.front().stamp_ns > max_age_ns_) {
      samples_.pop_front();
    }
  }

  std::deque<ImuGyroSample> samples_;
  StampNs max_age_ns_{250'000'000LL};
  std::size_t max_count_{4096};
};

enum class MeasurementKind : std::uint8_t { imu = 0, wheel = 1, visual = 2, lidar = 3 };

inline int measurement_kind_order(MeasurementKind kind)
{
  return static_cast<int>(kind);
}

}  // namespace adaptive_odom_filter
