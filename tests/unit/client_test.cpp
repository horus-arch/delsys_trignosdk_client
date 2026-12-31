/**
 * @file client_test.cpp
 * @brief The client from the network to the callbacks. The other side is a part of the test.
 */

#include "delsys_trignosdk_client/client.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <future>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "small_base.hpp"

namespace delsys_trignosdk_client::test
{
namespace
{

using std::chrono::milliseconds;

constexpr milliseconds kMargin{700}; /**< a loaded computer, and the way back */

/** @brief Runs something and gives its time. */
template <typename Function>
Clock::duration timeOf(Function function)
{
  const Clock::time_point start = Clock::now();
  function();
  return Clock::now() - start;
}

/** @brief Waits up to 3 s until something is true. */
bool waitUntil(const std::function<bool()> & is_true)
{
  for (int i = 0; i < 300 && !is_true(); ++i) {
    std::this_thread::sleep_for(milliseconds(10));
  }
  return is_true();
}

/* -- Without a base ---------------------------------------------------------------------------- */

TEST(WithoutABase, NothingWaitsWithoutAConnection)
{
  Client client;
  Emg emg;
  EXPECT_FALSE(client.isConnected());
  EXPECT_FALSE(client.getLatest(emg));
  EXPECT_EQ(client.startStreaming().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.stopStreaming().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.calibrate().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.report().health, Health::ERROR);
  EXPECT_TRUE(client.calibration().empty());
  EXPECT_TRUE(client.info().sensors.empty());
  EXPECT_FALSE(client.disconnect());
  EXPECT_FALSE(client.disconnect());
}

TEST(WithoutABase, ItIsNotFoundAtOnce)
{
  Settings settings;
  {
    const SmallBase base; /* its ports are free after it */
    settings = base.settings();
  }
  Client client;
  Error error;
  EXPECT_LT(timeOf([&] { error = client.connect(settings); }), kMargin);
  EXPECT_EQ(error.code, ErrorCode::NOT_FOUND) << error.message;
  settings.address = "trigno";
  EXPECT_EQ(client.connect(settings).code, ErrorCode::BAD_SETTINGS);
  settings.sensors.clear();
  EXPECT_EQ(client.connect(settings).code, ErrorCode::BAD_SETTINGS);
}

/* -- With the small base ----------------------------------------------------------------------- */

/** @brief A client and a small base. It keeps all that is called back. */
class ClientTest : public testing::Test
{
protected:
  ClientTest()
  {
    client_.onEmg([this](const Emg & emg) { keep(emg_, emg); });
    client_.onInertial([this](const InertialFrame & inertial) { keep(inertial_, inertial); });
    client_.onOther([this](const Others & others) { keep(others_, others); });
    client_.onError([this](const Error & error) { keep(errors_, error); });
    client_.onWarning([this](const std::string & text) { keep(warnings_, text); });
  }

  /** @brief Writes something down. */
  template <typename Item>
  void keep(std::vector<Item> & list, const Item & item)
  {
    const std::lock_guard lock(mutex_);
    list.push_back(item);
  }

  /** @brief Reads what was written down. */
  template <typename Item>
  std::vector<Item> read(const std::vector<Item> & list)
  {
    const std::lock_guard lock(mutex_);
    return list;
  }

  /** @brief Connects. */
  void connect()
  {
    const Error error = client_.connect(settings_);
    ASSERT_FALSE(error) << error.message;
    ASSERT_TRUE(client_.isConnected());
  }

  SmallBase base_;
  Settings settings_{base_.settings()};
  std::mutex mutex_;
  std::vector<Emg> emg_;
  std::vector<InertialFrame> inertial_;
  std::vector<Others> others_;
  std::vector<Error> errors_;
  std::vector<std::string> warnings_;
  Client client_; /* the last one: its thread writes the lists */
};

TEST_F(ClientTest, TheDataOfBothSensorsComesTogether)
{
  connect();
  EXPECT_EQ(client_.connect(settings_).code, ErrorCode::ALREADY_CONNECTED);
  EXPECT_TRUE(read(emg_).empty()) << "it is off until startStreaming()";
  ASSERT_FALSE(client_.startStreaming());
  ASSERT_TRUE(waitUntil([this] { return read(emg_).size() > 20 && read(inertial_).size() > 40; }));
  ASSERT_FALSE(client_.stopStreaming());
  const std::vector<Emg> all_emg = read(emg_);
  const std::vector<InertialFrame> all_inertial = read(inertial_);
  std::this_thread::sleep_for(milliseconds(50));
  EXPECT_EQ(read(emg_).size(), all_emg.size()) << "it is off";

  const Emg & emg = all_emg.front();
  EXPECT_NEAR(emg.rate, 1259.3, 0.1);
  ASSERT_EQ(emg.channels.size(), 2U);
  EXPECT_EQ(emg.channels[1].sensor, 1U);
  ASSERT_EQ(emg.channels[1].voltage.size(), 17U);
  EXPECT_NEAR(emg.channels[1].voltage[2], 603e-6, 1e-9);
  for (std::size_t i = 1; i < all_emg.size(); ++i) {
    EXPECT_GT(all_emg[i].time, all_emg[i - 1].time);
  }

  ASSERT_EQ(all_inertial.front().sensors.size(), 2U);
  EXPECT_NEAR(all_inertial.front().sensors[1].acceleration[2], 9.80665, 1e-6);
  EXPECT_NEAR(all_inertial.front().sensors[1].orientation[0], 1.0, 1e-6);
  for (std::size_t i = 1; i < all_inertial.size(); ++i) {
    EXPECT_GT(all_inertial[i].time, all_inertial[i - 1].time);
  }
  EXPECT_TRUE(read(others_).empty());

  InertialFrame latest;
  EXPECT_TRUE(client_.getLatest(latest));
  EXPECT_FALSE(client_.disconnect());
  EXPECT_EQ(base_.asked("QUIT"), 1U);
  EXPECT_FALSE(client_.isConnected());
  EXPECT_FALSE(client_.getLatest(latest));
  EXPECT_TRUE(read(errors_).empty());
}

TEST_F(ClientTest, EmgAndInertialDataOfARadioFrameFitTogether)
{
  connect();
  ASSERT_FALSE(client_.startStreaming());
  ASSERT_TRUE(waitUntil([this] { return read(inertial_).size() > 10; }));
  ASSERT_FALSE(client_.stopStreaming());
  std::size_t found = 0;
  for (const Emg & emg : read(emg_)) {
    for (const InertialFrame & inertial : read(inertial_)) {
      const Clock::duration after = inertial.time - emg.time;
      found += after >= Clock::duration(0) && after < milliseconds(14) ? 1U : 0U;
    }
  }
  EXPECT_GE(found + 2, read(inertial_).size()) << "each radio frame has the EMG and two moments";
}

TEST_F(ClientTest, TheRmsComesAsSomethingElse)
{
  base_.answer("SENSOR 7 CHANNEL 1 RATE?", "148.148");
  connect();
  ASSERT_FALSE(client_.startStreaming());
  ASSERT_TRUE(waitUntil([this] { return read(others_).size() > 3 && read(emg_).size() > 3; }));
  ASSERT_FALSE(client_.stopStreaming());
  EXPECT_EQ(read(emg_).front().channels.size(), 1U);
  ASSERT_EQ(read(others_).front().channels.size(), 1U);
  EXPECT_EQ(read(others_).front().channels[0].kind, ChannelKind::EMG_RMS);
  EXPECT_EQ(read(others_).front().channels[0].sensor, 1U);
}

/* -- Trouble ----------------------------------------------------------------------------------- */

/** @brief Says if a report has a word in its warning. */
bool warnsOf(const Report & report, const std::string & text)
{
  return report.warning.find(text) != std::string::npos;
}

/** @brief The numbers of the small base, with only zeros from the second sensor. */
double withoutTheSecond(Port port, std::size_t row, std::size_t column)
{
  const bool is_first = column < (port == Port::EMG ? 1U : 9U);
  return is_first ? SmallBase::flat(port, row, column) : 0.0;
}

TEST_F(ClientTest, ACriticalSensorThatIsSilentIsAnError)
{
  settings_.critical = {"right_shank"};
  connect();
  ASSERT_FALSE(client_.startStreaming());
  base_.send(withoutTheSecond);
  ASSERT_TRUE(waitUntil([this] { return !read(errors_).empty(); }));
  EXPECT_EQ(read(errors_).front().code, ErrorCode::SILENT);
  EXPECT_EQ(read(errors_).front().message, "No data from: right_shank.");
  EXPECT_TRUE(client_.isConnected()) << "what to do now is up to the program";
  EXPECT_TRUE(std::isnan(read(emg_).back().channels[1].voltage[0]));
  EXPECT_TRUE(std::isnan(read(inertial_).back().sensors[1].acceleration[0]));
  EXPECT_FALSE(std::isnan(read(inertial_).back().sensors[0].acceleration[0]));
  const Report report = client_.report();
  EXPECT_EQ(report.health, Health::ERROR);
  EXPECT_TRUE(report.sensors[0].is_connected);
  EXPECT_FALSE(report.sensors[1].is_connected);

  base_.send(SmallBase::flat);
  EXPECT_TRUE(waitUntil([this] { return client_.report().health != Health::ERROR; }));
  EXPECT_EQ(read(errors_).size(), 1U);
}

TEST_F(ClientTest, ASensorThatIsNotCriticalIsOnlyAWarning)
{
  settings_.critical = {"right_thigh"};
  connect();
  base_.send(withoutTheSecond);
  ASSERT_TRUE(
    waitUntil([this] { return warnsOf(client_.report(), "No data from: right_shank."); }));
  EXPECT_EQ(client_.report().health, Health::WARNING);
  base_.send(SmallBase::flat);
  EXPECT_TRUE(waitUntil([this] { return !warnsOf(client_.report(), "No data"); }));
  EXPECT_TRUE(read(errors_).empty());
}

TEST_F(ClientTest, WhenNothingComesItIsAlwaysAnErrorAndTheConnectionStays)
{
  settings_.critical = {"none"};
  connect();
  base_.run(false);
  ASSERT_TRUE(waitUntil([this] { return !read(errors_).empty(); }));
  EXPECT_EQ(read(errors_).front().code, ErrorCode::SILENT);
  EXPECT_TRUE(client_.isConnected());
  EXPECT_EQ(client_.report().health, Health::ERROR);
  base_.run(true);
  EXPECT_TRUE(waitUntil([this] { return client_.report().health != Health::ERROR; }));
  EXPECT_EQ(read(errors_).size(), 1U);
}

TEST_F(ClientTest, WithoutDataTheCalibrationIsLost)
{
  settings_.calibration_duration = milliseconds(500);
  settings_.lost_timeout = milliseconds(5000);
  settings_.critical = {"right_thigh"};
  connect();
  EXPECT_TRUE(warnsOf(client_.report(), "Not calibrated: right_thigh, right_shank."));
  ASSERT_FALSE(client_.calibrate());
  EXPECT_EQ(client_.report().health, Health::GOOD) << client_.report().message;

  base_.send(withoutTheSecond);
  const std::string text = "Not calibrated any more, because the data stopped: right_shank.";
  EXPECT_TRUE(waitUntil([&] { return warnsOf(client_.report(), text); }));
  EXPECT_FALSE(client_.calibration()[1].is_done);
  EXPECT_TRUE(read(errors_).empty());
  base_.run(false);
  EXPECT_TRUE(waitUntil([this] { return !read(errors_).empty(); }));
  EXPECT_EQ(read(errors_).at(0).code, ErrorCode::CALIBRATION_LOST) << "long before lost_timeout";
}

TEST_F(ClientTest, TheStopTriggerEndsIt)
{
  connect();
  base_.run(false);
  base_.say("STOPPED");
  ASSERT_TRUE(waitUntil([this] { return !read(errors_).empty(); }));
  EXPECT_EQ(read(errors_).front().code, ErrorCode::STOPPED);
  EXPECT_FALSE(client_.isConnected());
  EXPECT_NE(client_.report().message.find("trigger"), std::string::npos);
  connect();
}

TEST_F(ClientTest, ALostConnectionIsToldAndCanBeMadeAgain)
{
  connect();
  base_.cut();
  ASSERT_TRUE(waitUntil([this] { return !read(errors_).empty(); }));
  EXPECT_EQ(read(errors_).front().code, ErrorCode::LINK_LOST);
  EXPECT_FALSE(client_.isConnected());
  EXPECT_EQ(client_.startStreaming().code, ErrorCode::NOT_CONNECTED);
  connect();
  EXPECT_EQ(read(errors_).size(), 1U);
}

TEST_F(ClientTest, ConnectNamesTheSensorThatSendsNothing)
{
  base_.send(withoutTheSecond);
  const Error error = client_.connect(settings_);
  EXPECT_EQ(error.code, ErrorCode::SENSORS_MISSING);
  EXPECT_NE(error.message.find("right_shank"), std::string::npos) << error.message;
  EXPECT_FALSE(client_.isConnected());
  EXPECT_EQ(base_.asked("QUIT"), 1U);
}

TEST_F(ClientTest, DisconnectEndsAConnectThatWaits)
{
  base_.answer("SENSOR 7 TYPE?", ""); /* it never answers */
  settings_.connect_timeout = milliseconds(10000);
  auto waits = std::async(std::launch::async, [this] { return client_.connect(settings_); });
  std::this_thread::sleep_for(milliseconds(200));
  EXPECT_LT(timeOf([this] { client_.disconnect(); }), kMargin);
  EXPECT_EQ(waits.get().code, ErrorCode::CANCELLED);
}

TEST_F(ClientTest, AnExceptionInACallbackIsOnlyCounted)
{
  client_.onEmg([](const Emg &) { throw std::runtime_error("full"); });
  connect();
  static_cast<void>(client_.report());
  ASSERT_FALSE(client_.startStreaming());
  ASSERT_TRUE(waitUntil([this] { return read(inertial_).size() > 10; }));
  const Report report = client_.report();
  EXPECT_GT(report.callback_errors, 0U);
  EXPECT_TRUE(warnsOf(report, "A callback failed: full.")) << report.message;
}

TEST_F(ClientTest, ACallThatWaitsIsNotPossibleInsideACallback)
{
  std::atomic<ErrorCode> code{ErrorCode::NONE};
  client_.onEmg([&](const Emg &) { code = client_.disconnect().code; });
  connect();
  ASSERT_FALSE(client_.startStreaming());
  EXPECT_TRUE(waitUntil([&] { return code == ErrorCode::WRONG_THREAD; }));
  client_.disconnect(); /* before `code` is gone */
}

/* -- Calibration, trigger and the other calls -------------------------------------------------- */

TEST_F(ClientTest, ACalibrationTakesTheOffsetOff)
{
  settings_.calibration_duration = milliseconds(500);
  base_.send([](Port port, std::size_t row, std::size_t column) {
    return port == Port::AUX && column == 3 ? 1.0 : SmallBase::flat(port, row, column);
  });
  connect();
  InertialFrame inertial;
  ASSERT_TRUE(waitUntil([&] { return client_.getLatest(inertial); }));
  EXPECT_NEAR(inertial.sensors[0].angular_velocity[0], M_PI / 180.0, 1e-6);
  const Error error = client_.calibrate();
  ASSERT_FALSE(error) << error.message;
  EXPECT_NEAR(client_.calibration()[0].offset[0], M_PI / 180.0, 1e-6);
  std::this_thread::sleep_for(milliseconds(50));
  ASSERT_TRUE(client_.getLatest(inertial));
  EXPECT_NEAR(inertial.sensors[0].angular_velocity[0], 0.0, 1e-6);
}

TEST_F(ClientTest, WithoutAGyroscopeThereIsNoCalibration)
{
  for (const int place : {1, 7}) {
    base_.answer(sensorCommand(place, "AUXCHANNELCOUNT?"), "3");
  }
  connect();
  EXPECT_EQ(client_.calibrate().code, ErrorCode::NO_GYROSCOPE);
  EXPECT_EQ(client_.report().health, Health::GOOD) << "there is nothing to calibrate";
}

TEST_F(ClientTest, WithTheStartTriggerItWaits)
{
  base_.answer("START", "ARMED");
  settings_.trigger.start = true;
  connect();
  EXPECT_EQ(base_.asked("TRIGGER START ON"), 1U);
  std::this_thread::sleep_for(milliseconds(300)); /* longer than lost_timeout */
  EXPECT_TRUE(client_.report().waits_for_trigger);
  EXPECT_EQ(client_.report().health, Health::GOOD);
  base_.run(true);
  EXPECT_TRUE(waitUntil([this] { return !client_.report().waits_for_trigger; }));
  EXPECT_TRUE(read(errors_).empty());
  EXPECT_TRUE(read(warnings_).empty());
}

TEST_F(ClientTest, TheReportHasTheRates)
{
  settings_.inertial = false;
  connect();
  EXPECT_TRUE(std::isnan(client_.report().rate)) << "not known yet";
  std::this_thread::sleep_for(milliseconds(2300));
  const Report report = client_.report();
  EXPECT_EQ(report.health, Health::GOOD) << report.message;
  EXPECT_NEAR(report.rate, 74.1, 5.0);
  EXPECT_NEAR(report.sensors[1].rate, 74.1, 5.0);
  EXPECT_LT(report.sensors[1].age, 0.1);
  EXPECT_GT(report.sensors[1].received, 100U);
}

TEST_F(ClientTest, AskAndScanNeedNoSensors)
{
  settings_.sensors.clear();
  std::string answer;
  ASSERT_FALSE(client_.ask(settings_, "SENSOR 1 TYPE?", answer));
  EXPECT_EQ(answer, "14");
  ASSERT_FALSE(client_.ask(settings_, "SING", answer));
  EXPECT_EQ(answer, "INVALID COMMAND") << "this is an answer too";
  for (const int place : {1, 7}) {
    for (int channel = 2; channel <= 7; ++channel) {
      base_.answer(channelCommand(place, channel, "RATE?"), "148.148");
    }
  }
  BaseInfo found;
  const Error error = client_.scan(settings_, found);
  ASSERT_FALSE(error) << error.message;
  EXPECT_EQ(found.sensors.at(6).type, "Trigno Avanti");
  EXPECT_FALSE(client_.isConnected());
  EXPECT_EQ(client_.pairSensor(settings_, 17, milliseconds(10)).code, ErrorCode::BAD_SETTINGS);
  EXPECT_EQ(client_.pairSensor(settings_, 1, milliseconds(10)).code, ErrorCode::PLACE_TAKEN);
}

TEST_F(ClientTest, ManyThreadsAtOnce)
{
  settings_.connect_timeout = milliseconds(500);
  auto user = std::async(std::launch::async, [this] {
    for (int i = 0; i < 15; ++i) {
      static_cast<void>(client_.connect(settings_));
      static_cast<void>(client_.startStreaming());
    }
  });
  auto stopper = std::async(std::launch::async, [this] {
    for (int i = 0; i < 30; ++i) {
      client_.disconnect();
      std::this_thread::sleep_for(milliseconds(15));
    }
  });
  Emg emg;
  while (user.wait_for(milliseconds(1)) != std::future_status::ready) {
    static_cast<void>(client_.report());
    static_cast<void>(client_.getLatest(emg));
  }
  stopper.get();
}

}  // namespace
}  // namespace delsys_trignosdk_client::test
