/**
 * @file base_clock.cpp
 * @brief Finds the time of each radio frame.
 */

#include "timing/base_clock.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>

namespace delsys_trignosdk_client
{
namespace
{

constexpr std::size_t kRemember = 256; /**< radio frames: one port can be 3 s behind the other */

}  // namespace

BaseClock::BaseClock(double interval, TimeSource source)
: interval_(std::chrono::round<Clock::duration>(std::chrono::duration<double>(interval))),
  clock_(source)
{
}

Span BaseClock::spanOf(std::uint64_t counter, Clock::time_point arrival)
{
  const bool is_first = recent_.empty();
  if (!is_first && counter <= recent_.back().counter) { /* the other port was faster */
    const auto known = std::find_if(recent_.begin(), recent_.end(), [counter](const Known & one) {
      return one.counter >= counter;
    });
    return known->span;
  }
  const std::uint64_t steps = is_first ? 1 : counter - recent_.back().counter;
  Span span;
  span.end = clock_.stamp(interval_ * static_cast<Clock::rep>(steps), arrival);
  span.begin = span.end - interval_;
  if (!is_first) {
    span.begin = std::max(span.begin, recent_.back().span.end);
  }
  recent_.push_back({counter, span});
  if (recent_.size() > kRemember) {
    recent_.pop_front();
  }
  return span;
}

}  // namespace delsys_trignosdk_client
