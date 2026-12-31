/**
 * @file performance_test.cpp
 * @brief Measures how fast and how regularly the data comes from a real base.
 *
 *   performance_test 192.168.1.10                    all sensors that are on, for 30 s
 *   performance_test 192.168.1.10 1 2                only these two
 *   performance_test 192.168.1.10 --seconds 300      for longer
 *   performance_test 192.168.1.10 --mode 40          another mode for all sensors than the default
 *   performance_test 192.168.1.10 --save /tmp/res    another folder than performance_results
 *
 * The way of the data has three layers here:
 *
 *   sensor --[radio and base]--> Windows --[network]--> computer --[this library]--> your callback
 *
 * The base sends no time, so nobody can measure the first one from here. It records twice, each time
 * for half of the seconds: with the time as the library finds it, for the age of the data, and with
 * the time of the arrival, for the rest.
 *
 * The limits are at the top of this file. They are for a base near the sensors, and a cable.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "delsys_trignosdk_client/client.hpp"
#include "results.hpp"
#include "sensors.hpp"

namespace delsys_trignosdk_client::test
{
namespace
{

using Milliseconds = std::chrono::duration<double, std::milli>; /**< a time as a number */

constexpr double kPeriod = 13.5; /**< between two radio frames [ms] */

/* The limits. First guesses, made without a base: set them after the first runs with one. */
constexpr double kRateError = 0.02;    /**< part that the rate may be wrong */
constexpr double kAge = 50.0;          /**< p95 from the time of the data to your callback [ms] */
constexpr double kLibrary = 5.0;       /**< p99 of the time that this library needs [ms] */
constexpr double kAnswer = 100.0;      /**< mean time from a question to its answer [ms] */
constexpr double kBetweenPorts = 20.0; /**< p95 from the EMG to the inertial data of a frame [ms] */

Settings the_settings;                          /**< what all tests use */
int the_duration = 30;                          /**< how long it measures [s] */
std::string the_folder = "performance_results"; /**< where the results go */

/** @brief The data of one radio frame, and when the callback got it. */
struct Arrival
{
  Clock::time_point time;   /**< what the client gives as its time */
  Clock::time_point called; /**< when the callback was called */
};

/** @brief What came during one connection. */
struct Recording
{
  std::vector<Arrival> emg; /**< the first value of each radio frame */
  /** @brief The last value of each radio frame, inertial or else EMG: its time is the frame's. */
  std::vector<Arrival> frames;
  std::vector<double> rates; /**< radio frames per second that arrived, for each sensor [Hz] */
};

/**
 * @brief Gives the time between two moments.
 * @param from The first.
 * @param to The second.
 * @return The time [ms].
 */
double between(Clock::time_point from, Clock::time_point to)
{
  return Milliseconds(to - from).count();
}

/**
 * @brief Finds how long each radio frame was on its way, from its time to the callback.
 * @param recording The recording.
 * @return The times [ms].
 */
std::vector<double> agesOf(const Recording & recording)
{
  std::vector<double> all;
  all.reserve(recording.frames.size());
  for (const Arrival & frame : recording.frames) {
    all.push_back(between(frame.time, frame.called));
  }
  return all;
}

/**
 * @brief Two recordings, that all tests look at: one with the time as the library finds it, and one
 * with the time of the arrival.
 */
class PerformanceTest : public testing::Test
{
protected:
  /** @brief Connects and records, twice. */
  static void SetUpTestSuite()
  {
    results_ = std::make_unique<Results>(the_folder, "delsys_trignosdk_client");
    results_->print(
      "TRIGNO SDK PERFORMANCE TEST\n  Sensors: %zu\n  Duration: %d s", the_settings.sensors.size(),
      the_duration);
    client_ = std::make_unique<Client>();
    ASSERT_NO_FATAL_FAILURE(record(TimeSource::ESTIMATE, estimates_));
    ASSERT_NO_FATAL_FAILURE(record(TimeSource::ARRIVAL, arrivals_));
  }

  /**
   * @brief Connects, and records for half of the time. The connection stays.
   * @param source How the time of the data is found.
   * @param recording Gets all that comes.
   */
  static void record(TimeSource source, Recording & recording)
  {
    client_->disconnect();
    std::size_t moments = 0; /* of the inertial data, in one radio frame */
    std::size_t count = 0;
    client_->onEmg([&](const Emg & emg) {
      const Clock::time_point now = Clock::now();
      recording.emg.push_back({emg.time, now});
      if (moments == 0) {
        /* A frame that came early begins where the one before ended: its end is then too late. */
        const auto values = static_cast<double>(emg.channels.at(0).voltage.size());
        const std::chrono::duration<double> length((values - 1.0) / emg.rate);
        recording.frames.push_back(
          {std::min(emg.time + std::chrono::round<Clock::duration>(length), now), now});
      }
    });
    client_->onInertial([&](const InertialFrame & inertial) {
      if (moments > 0 && ++count % moments == 0) {
        recording.frames.push_back({inertial.time, Clock::now()});
      }
    });
    Settings settings = the_settings;
    settings.time_source = source;
    const Clock::time_point start = Clock::now();
    const Error error = client_->connect(settings);
    ASSERT_FALSE(error) << error.message;
    const BaseInfo info = client_->info();
    results_->print(
      "  Trigno Control Utility: %s\n  EMG: %.0f Hz\n  Inertial data: %.0f Hz\n"
      "  Connecting took: %.0f ms",
      info.version.c_str(), info.emg_rate, info.inertial_rate, between(start, Clock::now()));
    std::this_thread::sleep_for(std::chrono::seconds(2));

    moments = static_cast<std::size_t>(std::lround(info.inertial_rate * info.frame_interval));
    const Report before = client_->report();
    ASSERT_FALSE(client_->startStreaming());
    const Clock::time_point begin = Clock::now();
    const std::clock_t load = std::clock();
    std::this_thread::sleep_for(std::chrono::milliseconds(500 * the_duration));
    results_->print(
      "  Load: %.1f %% of one processor core",
      200.0 * static_cast<double>(std::clock() - load) / CLOCKS_PER_SEC / the_duration);
    const Report after = client_->report();
    const double seconds = between(begin, Clock::now()) / 1000.0;
    ASSERT_FALSE(client_->stopStreaming()); /* after it, nobody writes the lists any more */
    for (std::size_t i = 0; i < after.sensors.size(); ++i) {
      const auto received = after.sensors[i].received - before.sensors.at(i).received;
      recording.rates.push_back(static_cast<double>(received) / seconds);
    }
    ASSERT_GT(recording.emg.size(), 1U);
    ASSERT_GT(recording.frames.size(), 1U);
  }

  /** @brief Disconnects, and saves the results. */
  static void TearDownTestSuite()
  {
    client_.reset();
    results_.reset();
  }

  static inline std::unique_ptr<Client> client_;   /**< the connection */
  static inline std::unique_ptr<Results> results_; /**< the screen and the files */
  static inline Recording estimates_;              /**< with the time as the library finds it */
  static inline Recording arrivals_;               /**< with the time of the arrival */
};

TEST_F(PerformanceTest, Rate)
{
  results_->begin("RATE", "radio frames that arrived, in both recordings");
  for (const Recording * const recording : {&estimates_, &arrivals_}) {
    for (std::size_t i = 0; i < the_settings.sensors.size(); ++i) {
      const std::string & name = the_settings.sensors[i].name;
      const double rate = recording->rates.at(i);
      results_->print("  %s: %.2f of %.2f per second", name.c_str(), rate, 1000.0 / kPeriod);
      EXPECT_NEAR(rate, 1000.0 / kPeriod, kRateError * 1000.0 / kPeriod) << name;
    }
  }
}

TEST_F(PerformanceTest, JitterOfTheArrival)
{
  results_->begin("JITTER OF THE ARRIVAL", "time between two radio frames from the network");
  std::vector<double> intervals;
  for (std::size_t i = 1; i < arrivals_.frames.size(); ++i) {
    intervals.push_back(between(arrivals_.frames[i - 1].time, arrivals_.frames[i].time));
  }
  const Statistics all = results_->add("arrival_interval", intervals, {0.0, 3.0 * kPeriod});
  EXPECT_NEAR(all.mean, kPeriod, kPeriod / 4);
}

TEST_F(PerformanceTest, AgeOfTheData)
{
  results_->begin(
    "AGE OF THE DATA", "from its time to your callback: the network and this library");
  EXPECT_LT(results_->add("age", agesOf(estimates_)).p95, kAge);
}

TEST_F(PerformanceTest, LayerOfThisLibrary)
{
  results_->begin("THIS LIBRARY", "computer to callback: units, filter and calibration");
  EXPECT_LT(results_->add("library", agesOf(arrivals_)).p99, kLibrary);
}

TEST_F(PerformanceTest, AnswerOfTheBase)
{
  results_->begin("ANSWER OF THE BASE", "network and Windows, there and back");
  const double answer = 1000.0 * client_->info().answer_time;
  results_->print("  From a question to its answer: %.2f ms (mean)", answer);
  EXPECT_LT(answer, kAnswer);
}

TEST_F(PerformanceTest, FromTheEmgToTheInertialData)
{
  if (client_->info().inertial_rate == 0.0) {
    GTEST_SKIP() << "this mode has no inertial data";
  }
  results_->begin("BOTH PORTS", "callback of the EMG to that of the inertial data of a frame");
  std::vector<double> waited;
  std::size_t next = 0;
  for (const Arrival & emg : estimates_.emg) {
    while (next < estimates_.frames.size() && estimates_.frames[next].time < emg.time) {
      ++next;
    }
    if (
      next < estimates_.frames.size() &&
      between(emg.time, estimates_.frames[next].time) < 1.1 * kPeriod) {
      waited.push_back(between(emg.called, estimates_.frames[next].called));
    }
  }
  ASSERT_FALSE(waited.empty());
  EXPECT_LT(results_->add("ports", waited).p95, kBetweenPorts);
}

/**
 * @brief Reads the command.
 * @param words The words of it, without the options of GoogleTest.
 * @return False when something is wrong: then it has printed what.
 */
bool readCommand(const std::vector<std::string> & words)
{
  std::vector<std::string> others;
  std::string seconds;
  std::string mode;
  const std::map<std::string, std::string *> options{
    {"--seconds", &seconds}, {"--mode", &mode}, {"--save", &the_folder}};
  for (std::size_t i = 0; i < words.size(); ++i) {
    const auto option = options.find(words[i]);
    if (option != options.end() && i + 1 < words.size()) {
      *option->second = words[++i];
    } else if (words[i].front() == '-') {
      std::fprintf(
        stderr, "%s: only --seconds, --mode and --save, with a value.\n", words[i].c_str());
      return false;
    } else {
      others.push_back(words[i]);
    }
  }
  if (!seconds.empty()) {
    the_duration = std::max(1, std::atoi(seconds.c_str()));
  }
  const bool is_found = findSensors(others, the_settings);
  for (SensorSettings & sensor : the_settings.sensors) {
    sensor.mode = mode.empty() ? sensor.mode : std::atoi(mode.c_str());
  }
  return is_found;
}

}  // namespace
}  // namespace delsys_trignosdk_client::test

/**
 * @brief Finds the sensors, measures and prints the results.
 * @param argc Number of words of the command.
 * @param argv The words, see the top of this file.
 * @return 0 when all is within the limits.
 */
int main(int argc, char ** argv)
{
  using namespace delsys_trignosdk_client;
  testing::InitGoogleTest(&argc, argv); /* takes its own options out */
  if (testing::GTEST_FLAG(list_tests)) {
    return RUN_ALL_TESTS();
  }
  if (!test::readCommand({argv + 1, argv + argc})) {
    return 1;
  }
  return RUN_ALL_TESTS();
}
