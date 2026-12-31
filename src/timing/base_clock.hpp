/**
 * @file base_clock.hpp
 * @brief Finds the time of each radio frame.
 */

#pragma once

#include <cstdint>
#include <deque>

#include "delsys_trignosdk_client/types.hpp"
#include "timing/sample_clock.hpp"

namespace delsys_trignosdk_client
{

/** @brief When the values of one radio frame were measured: after `begin`, until `end`. */
struct Span
{
  Clock::time_point begin; /**< the end of the frame before it */
  Clock::time_point end;   /**< the time of its last value */
};

/** @brief Gives each radio frame its time. On both ports a frame gets the same. */
class BaseClock
{
public:
  /**
   * @brief Makes the clock. The first radio frame starts it.
   * @param interval Time between two radio frames [s].
   * @param source How it finds the time.
   */
  BaseClock(double interval, TimeSource source);

  /**
   * @brief Finds the time of a radio frame.
   * @param counter Its number. On each port they come in order.
   * @param arrival When it arrived.
   * @return Its time. It ends after the one before it, and not after its arrival.
   */
  Span spanOf(std::uint64_t counter, Clock::time_point arrival);

private:
  /** @brief A radio frame that one of the ports has brought already. */
  struct Known
  {
    std::uint64_t counter{0};
    Span span;
  };

  Clock::duration interval_; /**< time between two radio frames */
  SampleClock clock_;
  std::deque<Known> recent_; /**< the last radio frames; the newest is the last one */
};

}  // namespace delsys_trignosdk_client
