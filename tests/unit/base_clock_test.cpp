/**
 * @file base_clock_test.cpp
 * @brief The time of each radio frame, when they arrive late, together or slowly later.
 */

#include "timing/base_clock.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>

namespace delsys_trignosdk_client
{
namespace
{

using std::chrono::microseconds;
using std::chrono::milliseconds;

using Seconds = std::chrono::duration<double>;

constexpr double kInterval = 0.0135;                   /**< [s] */
constexpr microseconds kStep{13500};                   /**< the same */
const Clock::time_point kStart{std::chrono::hours(1)}; /**< when the base starts */

/** @brief Gives the arrival of a radio frame that needs some time. */
Clock::time_point arrivalOf(std::uint64_t counter, microseconds delay)
{
  return kStart + kStep * static_cast<std::int64_t>(counter + 1) + delay;
}

TEST(BaseClockTest, TheTimesHaveEqualStepsAlthoughTheArrivalsDoNot)
{
  BaseClock clock(kInterval, TimeSource::ESTIMATE);
  Span before = clock.spanOf(0, arrivalOf(0, milliseconds(2))); /* the fastest one */
  for (std::uint64_t i = 1; i < 300; ++i) {
    const Clock::time_point arrival = arrivalOf(i, microseconds(2000 + (i * 7919) % 30000));
    const Span span = clock.spanOf(i, arrival);
    EXPECT_LE(span.end, arrival) << "nothing comes from the future";
    EXPECT_LT(Seconds(span.end - before.end).count(), 1.07 * kInterval);
    EXPECT_GE(span.begin, before.end) << "two radio frames never lie over each other";
    before = span;
  }
  EXPECT_NEAR(Seconds(before.end - arrivalOf(299, milliseconds(2))).count(), 0.0, 0.01);
}

TEST(BaseClockTest, WithTheArrivalNothingIsCalculated)
{
  BaseClock clock(kInterval, TimeSource::ARRIVAL);
  for (std::uint64_t i = 0; i < 10; ++i) {
    const Clock::time_point arrival = arrivalOf(i, microseconds((i * 7919) % 9000));
    const Span span = clock.spanOf(i, arrival);
    EXPECT_EQ(span.end, arrival);
    EXPECT_LT(span.begin, span.end);
  }
}

TEST(BaseClockTest, BothPortsGetTheSameTime)
{
  BaseClock clock(kInterval, TimeSource::ESTIMATE);
  const Span emg_0 = clock.spanOf(0, arrivalOf(0, milliseconds(1)));
  const Span aux_0 = clock.spanOf(0, arrivalOf(0, milliseconds(4)));
  const Span emg_1 = clock.spanOf(1, arrivalOf(1, milliseconds(1)));
  const Span emg_2 = clock.spanOf(2, arrivalOf(2, milliseconds(1)));
  const Span aux_1 = clock.spanOf(1, arrivalOf(2, milliseconds(4)));
  EXPECT_EQ(emg_0.end, aux_0.end);
  EXPECT_EQ(emg_1.end, aux_1.end);
  EXPECT_GT(emg_2.end, emg_1.end);
}

TEST(BaseClockTest, AGroupThatArrivesTogetherIsSpreadAgain)
{
  BaseClock clock(kInterval, TimeSource::ESTIMATE);
  Span before = clock.spanOf(0, arrivalOf(0, milliseconds(1)));
  const Clock::time_point together = arrivalOf(20, milliseconds(1)); /* the network has waited */
  for (std::uint64_t i = 1; i <= 20; ++i) {
    const Span span = clock.spanOf(i, together);
    if (i < 18) { /* it counts a little faster, so the last ones come nearer to each other */
      EXPECT_NEAR(Seconds(span.end - before.end).count(), kInterval, 0.07 * kInterval);
    }
    EXPECT_GT(span.end, before.end);
    before = span;
  }
}

TEST(BaseClockTest, AfterASlowStartTheTimeStillGrows)
{
  BaseClock clock(kInterval, TimeSource::ESTIMATE);
  Span before = clock.spanOf(0, arrivalOf(0, milliseconds(200)));
  for (std::uint64_t i = 1; i < 30; ++i) {
    const Clock::time_point arrival = arrivalOf(i, milliseconds(i == 1 ? 190 : 1));
    const Span span = clock.spanOf(i, arrival);
    EXPECT_GT(span.end, before.end);
    EXPECT_GE(span.begin, before.end);
    before = span;
  }
}

}  // namespace
}  // namespace delsys_trignosdk_client
