/**
 * @file feature_test.cpp
 * @brief Tests each feature with a real base. Lay all sensors flat and still on a table.
 *
 *   feature_test 192.168.1.10                                all sensors that are on
 *   feature_test 192.168.1.10 1 2                            only these two
 *   feature_test 192.168.1.10 --gtest_filter=-Interactive*   without the tests that need a person
 *
 * The sensors get mode 64: raw EMG, accelerometer and gyroscope. So they must be of the Avanti kind.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <future>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "delsys_trignosdk_client/client.hpp"
#include "sensors.hpp"

namespace delsys_trignosdk_client::test
{
namespace
{

using namespace std::chrono_literals;

constexpr double kSmallAngle = 0.05;     /**< two directions are the same: 3 degrees [rad] */
constexpr double kSmallAccel = 0.5;      /**< two accelerations are the same [m/s^2] */
constexpr double kEnoughData = 0.9;      /**< part of the data that must arrive */
constexpr double kFrames = 1.0 / 0.0135; /**< radio frames per second [Hz] */

Settings the_settings; /**< the sensors that main() has found, and what all tests use */

/* -- Calculations ------------------------------------------------------------------------------ */

/**
 * @brief Gives the length of a vector.
 * @param v The vector.
 * @return Its length.
 */
double lengthOf(const Vector3 & v)
{
  return std::hypot(v[0], v[1], v[2]);
}

/**
 * @brief Turns a vector of the sensor into the fixed frame.
 * @param q The orientation of the sensor.
 * @param v The vector, along the axes of the sensor.
 * @return The same vector, along the axes of the fixed frame.
 */
Vector3 rotate(const Quaternion & q, const Vector3 & v)
{
  const auto & [w, x, y, z] = q;
  return {
    (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
    2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
    2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]};
}

/* -- The connection of all tests --------------------------------------------------------------- */

/** @brief What the client called back during FeatureTest::record(). */
struct Recording
{
  std::vector<Emg> emg;                /**< one for each radio frame */
  std::vector<InertialFrame> inertial; /**< one for each moment */
};

/** @brief One connection to the base, for all tests of a group. */
class FeatureTest : public testing::Test
{
protected:
  /** @brief Connects, and gives the filters some seconds to find the vertical. */
  static void SetUpTestSuite()
  {
    client_ = std::make_unique<Client>();
    client_->onEmg([](const Emg & emg) { recording_.emg.push_back(emg); });
    client_->onInertial(
      [](const InertialFrame & inertial) { recording_.inertial.push_back(inertial); });
    client_->onError([](const Error & error) { last_error_ = error.code; });
    client_->onWarning([](const std::string & text) { std::puts(text.c_str()); });
    connect(the_settings);
  }

  /** @brief Disconnects. */
  static void TearDownTestSuite() { client_.reset(); }

  /**
   * @brief Connects with other settings.
   * @param settings The settings.
   */
  static void connect(const Settings & settings)
  {
    client_->disconnect();
    last_error_ = ErrorCode::NONE;
    std::puts("Connecting. Lay the sensors flat and still on the table.");
    const Error error = client_->connect(settings);
    ASSERT_FALSE(error) << error.message;
    std::this_thread::sleep_for(8s);
  }

  /**
   * @brief Turns the data on for some time. Nobody writes the recording when it is off.
   * @param duration How long.
   * @return All that came.
   */
  static Recording record(std::chrono::milliseconds duration)
  {
    recording_ = {};
    const Error error = client_->startStreaming();
    EXPECT_FALSE(error) << error.message;
    std::this_thread::sleep_for(duration);
    EXPECT_FALSE(client_->stopStreaming());
    return std::exchange(recording_, {});
  }

  /**
   * @brief Names a sensor, for the message of a test.
   * @param sensor Its place in the settings.
   * @return Its name.
   */
  static std::string nameOf(std::size_t sensor) { return the_settings.sensors.at(sensor).name; }

  static inline std::unique_ptr<Client> client_;                     /**< the connection */
  static inline Recording recording_;                                /**< see record() */
  static inline std::atomic<ErrorCode> last_error_{ErrorCode::NONE}; /**< of onError() */
};

/* -- Without a connection ---------------------------------------------------------------------- */

TEST(BaseTest, AScanKnowsEachSensor)
{
  Client client;
  BaseInfo found;
  const Error error = client.scan(the_settings, found);
  ASSERT_FALSE(error) << error.message;
  EXPECT_FALSE(found.version.empty());
  EXPECT_NEAR(found.frame_interval, 1.0 / kFrames, 1e-4);
  ASSERT_EQ(found.sensors.size(), 16U);
  for (const SensorSettings & wanted : the_settings.sensors) {
    const SensorInfo & sensor = found.sensors.at(static_cast<std::size_t>(wanted.number) - 1);
    EXPECT_TRUE(sensor.is_on) << wanted.name;
    EXPECT_FALSE(sensor.serial.empty()) << wanted.name;
    EXPECT_FALSE(sensor.channels.empty()) << wanted.name;
    for (const ChannelInfo & channel : sensor.channels) {
      EXPECT_FALSE(channel.unit.empty()) << wanted.name;
      EXPECT_GT(channel.rate, 0.0) << wanted.name;
    }
  }
}

TEST(BaseTest, TheBaseAnswersAnyQuestion)
{
  Client client;
  std::string answer;
  const Error error = client.ask(the_settings, "TRIGGER?", answer);
  ASSERT_FALSE(error) << error.message;
  EXPECT_NE(answer.find("START"), std::string::npos) << answer;
}

/* -- Data -------------------------------------------------------------------------------------- */

TEST_F(FeatureTest, IsConnected)
{
  EXPECT_TRUE(client_->isConnected());
  EXPECT_EQ(client_->connect(the_settings).code, ErrorCode::ALREADY_CONNECTED);
  const BaseInfo info = client_->info();
  ASSERT_EQ(info.sensors.size(), the_settings.sensors.size());
  for (std::size_t i = 0; i < info.sensors.size(); ++i) {
    EXPECT_EQ(info.sensors[i].mode, the_settings.sensors[i].mode) << nameOf(i);
  }
}

TEST_F(FeatureTest, TheDataComesInOrder)
{
  const Recording recording = record(3s);
  EXPECT_GT(static_cast<double>(recording.emg.size()), kEnoughData * 3 * kFrames);
  for (std::size_t i = 1; i < recording.emg.size(); ++i) {
    ASSERT_GT(recording.emg[i].time, recording.emg[i - 1].time);
    ASSERT_LT(recording.emg[i].time - recording.emg[i - 1].time, 500ms);
  }
  const double rate = client_->info().inertial_rate;
  EXPECT_GT(static_cast<double>(recording.inertial.size()), kEnoughData * 3 * rate);
  for (std::size_t i = 1; i < recording.inertial.size(); ++i) {
    ASSERT_GT(recording.inertial[i].time, recording.inertial[i - 1].time);
  }
}

TEST_F(FeatureTest, EachRadioFrameHasAllSensors)
{
  const Recording recording = record(1s);
  for (const Emg & emg : recording.emg) {
    ASSERT_EQ(emg.channels.size(), the_settings.sensors.size());
    for (const EmgChannel & channel : emg.channels) {
      ASSERT_EQ(channel.voltage.size(), emg.channels.front().voltage.size());
    }
  }
  for (const InertialFrame & inertial : recording.inertial) {
    ASSERT_EQ(inertial.sensors.size(), the_settings.sensors.size());
  }
}

TEST_F(FeatureTest, GoesOnMeasuringWhileTheDataIsOff)
{
  Emg before;
  Emg after;
  ASSERT_TRUE(client_->getLatest(before));
  std::this_thread::sleep_for(500ms);
  ASSERT_TRUE(client_->getLatest(after));
  EXPECT_GT(after.time, before.time);
}

TEST_F(FeatureTest, TheEmgIsWithinItsRange)
{
  const Recording recording = record(1s);
  ASSERT_FALSE(recording.emg.empty());
  for (const EmgChannel & channel : recording.emg.back().channels) {
    const double range = client_->info().sensors.at(channel.sensor).emg_range;
    for (const double voltage : channel.voltage) {
      EXPECT_LE(std::abs(voltage), 1.1 * range) << nameOf(channel.sensor);
    }
  }
}

/* -- Calibration ------------------------------------------------------------------------------- */

TEST_F(FeatureTest, ACalibrationTakesTheOffsetAwayAndBeginsTheHeadingAgain)
{
  EXPECT_NE(client_->report().warning.find("Not calibrated"), std::string::npos);
  const Error error = client_->calibrate();
  ASSERT_FALSE(error) << error.message;
  for (const Calibration & calibration : client_->calibration()) {
    EXPECT_TRUE(calibration.is_done);
  }
  std::this_thread::sleep_for(200ms); /* it counts from the next moment on */
  const Recording recording = record(3s);
  ASSERT_FALSE(recording.inertial.empty());
  for (std::size_t i = 0; i < the_settings.sensors.size(); ++i) {
    Vector3 sum{};
    double count = 0.0;
    for (const InertialFrame & inertial : recording.inertial) {
      const Vector3 & values = inertial.sensors.at(i).angular_velocity;
      if (std::isnan(values[0])) {
        continue; /* lost on the radio */
      }
      count += 1.0;
      for (std::size_t axis = 0; axis < sum.size(); ++axis) {
        sum[axis] += values[axis];
      }
    }
    EXPECT_GT(count, 0.0) << nameOf(i);
    EXPECT_LT(lengthOf(sum) / count, 0.005) << nameOf(i);
    const InertialSample & last = recording.inertial.back().sensors.at(i);
    const Vector3 up = rotate(last.orientation, last.acceleration);
    EXPECT_NEAR(up[0], 0.0, kSmallAccel) << nameOf(i);
    EXPECT_NEAR(up[1], 0.0, kSmallAccel) << nameOf(i);
    EXPECT_NEAR(up[2], lengthOf(last.acceleration), kSmallAccel) << nameOf(i);
    const Vector3 x = rotate(last.orientation, {1.0, 0.0, 0.0});
    EXPECT_NEAR(std::atan2(x[1], x[0]), 0.0, kSmallAngle) << nameOf(i) << ": does it lie flat?";
  }
}

TEST_F(FeatureTest, OnlyOneCalibrationAtATime)
{
  std::future<Error> first = std::async(std::launch::async, [] { return client_->calibrate(); });
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(client_->calibrate().code, ErrorCode::CALIBRATING);
  const Error error = first.get();
  EXPECT_FALSE(error) << error.message;
}

/* -- Report and other settings ----------------------------------------------------------------- */

TEST_F(FeatureTest, TheReportKnowsEachSensor)
{
  std::this_thread::sleep_for(3s); /* the rates are of the last 2 s */
  const Report report = client_->report();
  EXPECT_NE(report.health, Health::ERROR) << report.message;
  EXPECT_NEAR(report.rate, kFrames, 2.0);
  ASSERT_EQ(report.sensors.size(), the_settings.sensors.size());
  for (const SensorReport & sensor : report.sensors) {
    EXPECT_TRUE(sensor.is_connected) << sensor.name;
    EXPECT_GT(sensor.rate, kEnoughData * kFrames) << sensor.name;
  }
}

TEST_F(FeatureTest, CanConnectAgainWithAnotherRangeAndBandwidth)
{
  EXPECT_FALSE(client_->disconnect());
  EXPECT_FALSE(client_->isConnected());
  for (const bool is_low : {true, false}) { /* the second time as Delsys delivers them */
    Settings settings = the_settings;
    for (SensorSettings & sensor : settings.sensors) {
      sensor.range = is_low ? EmgRange::LOW : EmgRange::HIGH;
      sensor.bandwidth = is_low ? EmgBandwidth::WIDE : EmgBandwidth::NARROW;
    }
    ASSERT_NO_FATAL_FAILURE(connect(settings));
    for (const SensorInfo & sensor : client_->info().sensors) {
      EXPECT_NEAR(sensor.emg_range, is_low ? 0.0055 : 0.011, 1e-6) << sensor.name;
      EXPECT_NEAR(sensor.high_pass, is_low ? 10.0 : 20.0, 1e-6) << sensor.name;
    }
  }
}

/* -- With a person ----------------------------------------------------------------------------- */

/** @brief Tests that ask you to do something, with a new connection. */
class InteractiveTest : public FeatureTest
{
protected:
  /**
   * @brief Asks the person to do something.
   * @param what What to do.
   * @return False when the person does not want to, or nobody is there.
   */
  static bool ask(const std::string & what)
  {
    std::cout << "\n" << what << " Then press ENTER, or s and ENTER to leave this test out: ";
    std::string answer;
    return std::getline(std::cin, answer) && answer != "s";
  }

  /** @brief Waits up to 5 s for an error of the connection. */
  static ErrorCode waitForError()
  {
    for (int i = 0; i < 50 && last_error_ == ErrorCode::NONE; ++i) {
      std::this_thread::sleep_for(100ms);
    }
    return last_error_;
  }
};

TEST_F(InteractiveTest, ASensorThatIsAwayIsNoticed)
{
  if (!ask("Put the first sensor into its charging case.")) {
    GTEST_SKIP();
  }
  EXPECT_EQ(waitForError(), ErrorCode::SILENT);
  EXPECT_FALSE(client_->report().sensors.front().is_connected);
  EXPECT_TRUE(client_->isConnected());
  if (!ask("Take it out of the case, and wait until it is on.")) {
    GTEST_SKIP();
  }
  std::this_thread::sleep_for(2s);
  EXPECT_TRUE(client_->report().sensors.front().is_connected);
  EXPECT_FALSE(client_->calibration().front().is_done);
  last_error_ = ErrorCode::NONE;
}

TEST_F(InteractiveTest, AConnectionThatIsGoneIsNoticed)
{
  if (!ask("Close the Trigno Control Utility.")) {
    GTEST_SKIP();
  }
  EXPECT_EQ(waitForError(), ErrorCode::LINK_LOST);
  EXPECT_FALSE(client_->isConnected());
  if (!ask("Start the Trigno Control Utility again, and wait until it shows the sensors.")) {
    GTEST_SKIP();
  }
  ASSERT_NO_FATAL_FAILURE(connect(the_settings));
  EXPECT_TRUE(client_->isConnected());
}

TEST_F(InteractiveTest, ItWaitsForTheStartTrigger)
{
  if (!ask("For this test the base needs something that gives a start trigger. Is it connected?")) {
    GTEST_SKIP();
  }
  Settings settings = the_settings;
  settings.trigger.start = true;
  ASSERT_NO_FATAL_FAILURE(connect(settings));
  EXPECT_TRUE(client_->report().waits_for_trigger);
  if (!ask("Give the start trigger.")) {
    GTEST_SKIP();
  }
  std::this_thread::sleep_for(1s);
  EXPECT_FALSE(client_->report().waits_for_trigger);
}

}  // namespace
}  // namespace delsys_trignosdk_client::test

/**
 * @brief Finds the sensors and runs the tests.
 * @param argc Number of words of the command.
 * @param argv The words: options of GoogleTest, the address, and the places of the sensors.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  using namespace delsys_trignosdk_client;
  testing::InitGoogleTest(&argc, argv); /* takes its own options out */
  if (testing::GTEST_FLAG(list_tests)) {
    return RUN_ALL_TESTS();
  }
  if (!test::findSensors({argv + 1, argv + argc}, test::the_settings)) {
    return 1;
  }
  return RUN_ALL_TESTS();
}
