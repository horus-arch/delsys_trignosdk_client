/**
 * @file base_test.cpp
 * @brief Finding the sensors, setting them up, and where their values are.
 */

#include "connection/base.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include "small_base.hpp"

namespace delsys_trignosdk_client::test
{
namespace
{

using std::chrono::milliseconds;

/** @brief A connection to the small base. */
class BaseTest : public testing::Test
{
protected:
  /** @brief Connects and sets everything up. */
  Error setUp()
  {
    if (Error error = port_.open(settings_, true); error) {
      return error;
    }
    base_ = std::make_unique<Base>(port_, settings_);
    return base_->setUp();
  }

  /** @brief Expects that setting up ends with an error. */
  void expectError(ErrorCode code, const std::string & word)
  {
    const Error error = setUp();
    EXPECT_EQ(error.code, code) << error.message;
    EXPECT_NE(error.message.find(word), std::string::npos) << error.message;
  }

  SmallBase small_;
  Settings settings_{small_.settings()};
  Network network_;
  CommandPort port_{network_, [] { return false; }};
  std::unique_ptr<Base> base_;
};

/* -- Setting up -------------------------------------------------------------------------------- */

TEST_F(BaseTest, FindsEverythingAboutTwoSensors)
{
  const Error error = setUp();
  ASSERT_FALSE(error) << error.message;
  const Layout & layout = base_->layout();
  EXPECT_DOUBLE_EQ(layout.frame_interval, 0.0135);
  EXPECT_EQ(layout.rows[0], 17U);
  EXPECT_EQ(layout.rows[1], 2U);
  const SensorLayout & shank = layout.sensors[1];
  EXPECT_EQ(shank.ports[0].first, 6U);
  EXPECT_EQ(shank.ports[0].count, 1U);
  EXPECT_EQ(shank.ports[1].first, 54U);
  EXPECT_EQ(shank.ports[1].count, 6U);
  EXPECT_EQ(shank.acceleration->first, 54U);
  EXPECT_EQ(shank.angular_velocity->first, 57U);
  EXPECT_FALSE(shank.magnetic_field);

  EXPECT_TRUE(base_->warnings().empty());
  const BaseInfo & info = base_->info();
  EXPECT_EQ(info.version, "3.6.0");
  EXPECT_EQ(info.serial, "BID: 0222");
  EXPECT_NEAR(info.emg_rate, 1259.3, 0.1);
  EXPECT_NEAR(info.inertial_rate, 148.1, 0.1);
  EXPECT_LT(info.answer_time, 0.1);
  EXPECT_EQ(info.sensors[1].type, "Trigno Avanti");
  EXPECT_EQ(info.sensors[1].serial, "SID-1007");
  EXPECT_EQ(info.sensors[1].mode, 64);
  EXPECT_DOUBLE_EQ(info.sensors[1].emg_range, 0.011);
  EXPECT_DOUBLE_EQ(info.sensors[1].high_pass, 20.0);
  EXPECT_EQ(info.sensors[1].channels.size(), 7U);
  EXPECT_EQ(small_.asked("SENSOR 1 SETMODE 64"), 0U) << "it has this mode already";
}

TEST_F(BaseTest, ABaseThatCountsFrom0IsUnderstood)
{
  small_.answer("SENSOR 1 STARTINDEX?", "0");
  small_.answer("SENSOR 7 STARTINDEX?", "8"); /* others before it need two places */
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->layout().sensors[0].ports[0].first, 0U);
  EXPECT_EQ(base_->layout().sensors[1].ports[0].first, 8U);
  EXPECT_EQ(base_->layout().sensors[1].ports[1].first, 72U);
}

TEST_F(BaseTest, ASensorThatIsOffDoesNotSayHowTheBaseCounts)
{
  small_.answer("SENSOR 1 ACTIVE?", "NO");
  small_.answer("SENSOR 1 STARTINDEX?", "214748365"); /* what a real base says */
  settings_.sensors.erase(settings_.sensors.begin());
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->layout().sensors[0].ports[0].first, 6U);
}

TEST_F(BaseTest, AFirstSensorWithoutAnIndexNeedsTheSetting)
{
  small_.answer("SENSOR 1 STARTINDEX?", "CANNOT COMPLETE");
  settings_.sensors.erase(settings_.sensors.begin());
  expectError(ErrorCode::WRONG_ANSWER, "first_index");
  settings_.first_index = 1;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->layout().sensors[0].ports[0].first, 6U);
}

TEST_F(BaseTest, ASensorGetsItsModeRangeAndBandwidth)
{
  small_.answer("SENSOR 7 MODE?", "MODE 40");
  small_.answer("SENSOR 7 SETMODE 64", "Sensor 7 set to MODE 64");
  small_.answer("SENSOR 7 SETRANGE LOW", "OK");
  small_.answer("SENSOR 7 SETBANDWIDTH WIDE", "OK");
  settings_.sensors[1].range = EmgRange::LOW;
  settings_.sensors[1].bandwidth = EmgBandwidth::WIDE;
  const Error error = setUp();
  ASSERT_FALSE(error) << error.message;
  EXPECT_EQ(small_.asked("SENSOR 7 SETMODE 64"), 1U);
  EXPECT_EQ(small_.asked("SENSOR 7 SETRANGE LOW"), 1U);
  EXPECT_EQ(small_.asked("SENSOR 7 SETBANDWIDTH WIDE"), 1U);
}

TEST_F(BaseTest, AModeThatIsNotPossibleIsAnError)
{
  settings_.sensors[1].mode = 999;
  expectError(ErrorCode::WRONG_ANSWER, "right_shank (sensor 7) does not take mode 999");
}

TEST_F(BaseTest, WithModeMinus1TheSensorStaysAsItIs)
{
  small_.answer("SENSOR 7 MODE?", "MODE 40");
  settings_.sensors[1].mode = -1;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->info().sensors[1].mode, 40);
}

TEST_F(BaseTest, AllMissingSensorsAreNamed)
{
  small_.answer("SENSOR 1 PAIRED?", "NO");
  small_.answer("SENSOR 7 ACTIVE?", "NO");
  expectError(
    ErrorCode::SENSORS_MISSING,
    "right_thigh (sensor 1) is not paired, right_shank (sensor 7) is off");
  settings_.critical = {"none"};
  expectError(ErrorCode::SENSORS_MISSING, "right_thigh");
}

TEST_F(BaseTest, ASensorThatIsNotCriticalCanBeMissing)
{
  small_.answer("SENSOR 7 ACTIVE?", "NO");
  settings_.critical = {"right_shank"};
  expectError(ErrorCode::SENSORS_MISSING, "right_shank (sensor 7) is off");
  settings_.critical = {"right_thigh"};
  ASSERT_FALSE(setUp());
  EXPECT_TRUE(base_->layout().sensors[0].is_on);
  EXPECT_FALSE(base_->layout().sensors[1].is_on);
  ASSERT_EQ(base_->warnings().size(), 1U);
  EXPECT_NE(base_->warnings()[0].find("right_shank"), std::string::npos);
}

TEST_F(BaseTest, ATriggerOfAnotherProgramIsTurnedOff)
{
  small_.answer("TRIGGER?", "START ON STOP OFF");
  settings_.trigger.stop = true;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(small_.asked("TRIGGER START OFF"), 1U);
  EXPECT_EQ(small_.asked("TRIGGER STOP ON"), 1U);
}

TEST_F(BaseTest, BackwardsCompatibilityIsOffUnlessItIsWanted)
{
  ASSERT_FALSE(setUp());
  EXPECT_EQ(small_.asked("BACKWARDS COMPATIBILITY OFF"), 1U);
  settings_.backwards_compatibility = true;
  settings_.upsampling = true;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(small_.asked("BACKWARDS COMPATIBILITY ON"), 1U);
  EXPECT_EQ(small_.asked("UPSAMPLE ON"), 1U);
}

TEST_F(BaseTest, BackwardsCompatibilityHasFixedRatesWhateverTheBaseSays)
{
  small_.answer("UPSAMPLE OFF", "OK");
  small_.answer("MAX SAMPLES EMG?", "29");
  small_.answer("MAX SAMPLES AUX?", "1");
  settings_.backwards_compatibility = true;
  settings_.upsampling = true;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->layout().rows[0], 27U);
  EXPECT_EQ(base_->layout().rows[1], 2U);
  EXPECT_NEAR(base_->info().emg_rate, 2000.0, 1e-6);
  settings_.upsampling = false;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->layout().rows[0], 15U);
}

/* -- The channels ------------------------------------------------------------------------------ */

TEST_F(BaseTest, TheRmsOfTheEmgIsNoRawEmg)
{
  small_.answer("SENSOR 7 CHANNEL 1 RATE?", "148.148");
  ASSERT_FALSE(setUp());
  const SensorLayout & layout = base_->layout().sensors[1];
  EXPECT_TRUE(layout.emg_scales.empty());
  ASSERT_EQ(layout.others[0].size(), 1U);
  EXPECT_EQ(layout.others[0][0].kind, ChannelKind::EMG_RMS);
}

TEST_F(BaseTest, TheOrientationOfTheSensorItselfNeedsItsFilter)
{
  small_.answer("SENSOR 1 MODE?", "MODE 66");
  small_.answer("SENSOR 1 AUXCHANNELCOUNT?", "4");
  for (int channel = 2; channel <= 5; ++channel) {
    small_.answer("SENSOR 1 CHANNEL " + std::to_string(channel) + " UNITS?", "Q");
  }
  settings_.sensors[0].mode = -1;
  ASSERT_FALSE(setUp());
  EXPECT_FALSE(base_->layout().sensors[0].isInertial());
  ASSERT_EQ(base_->layout().sensors[0].others[1].size(), 4U);
  EXPECT_EQ(base_->layout().sensors[0].others[1][3].kind, ChannelKind::ORIENTATION);
  ASSERT_EQ(base_->warnings().size(), 1U);
  EXPECT_NE(base_->warnings()[0].find("\"device\""), std::string::npos) << base_->warnings()[0];

  settings_.filter = Filter::DEVICE;
  ASSERT_FALSE(setUp());
  EXPECT_EQ(base_->layout().sensors[0].orientation, 0U);
  EXPECT_TRUE(base_->layout().sensors[0].others[1].empty());
  EXPECT_FALSE(base_->layout().sensors[1].orientation) << "it is in mode 64";
  ASSERT_EQ(base_->warnings().size(), 1U) << "only for the second sensor";
}

TEST_F(BaseTest, ASlowerSensorIsResampledAndThisIsSaid)
{
  small_.answer("SENSOR 7 CHANNEL 1 RATE?", "INVALID COMMAND");
  small_.answer("SENSOR 7 CHANNEL 1 RATES?", "963.0");
  ASSERT_FALSE(setUp());
  ASSERT_EQ(base_->warnings().size(), 1U);
  EXPECT_NE(base_->warnings()[0].find("963 Hz"), std::string::npos) << base_->warnings()[0];
}

TEST_F(BaseTest, AnUnknownUnitIsNeverGuessed)
{
  small_.answer("SENSOR 7 CHANNEL 5 UNITS?", "furlongs");
  ASSERT_FALSE(setUp());
  const SensorLayout & layout = base_->layout().sensors[1];
  EXPECT_FALSE(layout.angular_velocity) << "it has only two axes";
  EXPECT_EQ(layout.others[1].size(), 3U);
  ASSERT_EQ(base_->warnings().size(), 1U);
  EXPECT_NE(base_->warnings()[0].find("furlongs"), std::string::npos);

  small_.answer("SENSOR 7 CHANNEL 1 UNITS?", "furlongs");
  expectError(ErrorCode::WRONG_ANSWER, "furlongs");
}

TEST_F(BaseTest, FootSwitchesAreOnBothPortsAndCanRest)
{
  small_.answer("SENSOR 7 TYPE?", "20");
  small_.answer("SENSOR 7 AUXCHANNELCOUNT?", "3");
  for (const int channel : {2, 3, 4}) {
    small_.answer(channelCommand(7, channel, "UNITS?"), "Volts");
  }
  ASSERT_FALSE(setUp());
  const SensorLayout & layout = base_->layout().sensors[1];
  EXPECT_TRUE(layout.emg_scales.empty());
  ASSERT_EQ(layout.others[0].size(), 1U);
  ASSERT_EQ(layout.others[1].size(), 3U);
  EXPECT_EQ(layout.others[1][2].kind, ChannelKind::FOOT_SWITCH);
  EXPECT_EQ(layout.others[1][2].channel, 3U);
  EXPECT_EQ(layout.others[1][2].column, 56U);
  EXPECT_FALSE(layout.ports[0].shows_loss);
  EXPECT_FALSE(layout.ports[1].shows_loss);
}

TEST_F(BaseTest, ChannelsThatDoNotFitAreAnError)
{
  small_.answer("SENSOR 7 STARTINDEX?", "16");
  small_.answer("SENSOR 7 EMGCHANNELCOUNT?", "2");
  small_.answer("SENSOR 7 CHANNEL 2 UNITS?", "Volts");
  small_.answer("SENSOR 7 CHANNEL 2 RATE?", "1259.259");
  small_.answer("SENSOR 7 CHANNEL 8 UNITS?", "deg/s");
  expectError(ErrorCode::WRONG_ANSWER, "does not fit");
}

/* -- The connection ---------------------------------------------------------------------------- */

TEST_F(BaseTest, TheControlOfAnotherProgramIsRespected)
{
  small_.answer("MASTER?", "NO");
  expectError(ErrorCode::NOT_ALLOWED, "take_control");
  EXPECT_FALSE(port_.open(settings_, false)) << "to look at it is allowed";
  port_.close();
  EXPECT_EQ(small_.asked("QUIT"), 0U) << "this would stop the data of the other one";

  small_.answer("MASTER", "NEW MASTER");
  settings_.take_control = true;
  EXPECT_FALSE(setUp());
}

TEST_F(BaseTest, WaitsUntilTheBaseGivesTheControlBack)
{
  small_.answer("MASTER?", "NO");
  auto later = std::async(std::launch::async, [this] {
    std::this_thread::sleep_for(milliseconds(150));
    small_.answer("MASTER?", "YES");
  });
  const Error error = setUp();
  EXPECT_FALSE(error) << error.message;
}

TEST_F(BaseTest, AQuestionWithoutAnAnswerEndsInTime)
{
  small_.answer("SENSOR 7 TYPE?", "");
  expectError(ErrorCode::NO_ANSWER, "SENSOR 7 TYPE?");
}

/* -- Scan and pair ----------------------------------------------------------------------------- */

TEST_F(BaseTest, AScanShowsAll16Places)
{
  small_.answer("SENSOR 1 CHANNEL 1 GAIN?", "300");
  settings_.sensors.clear();
  ASSERT_FALSE(port_.open(settings_, false));
  Base base(port_, settings_);
  small_.answer("SENSOR 1 CHANNEL 2 RATE?", "148.148");
  for (const int channel : {2, 3, 4, 5, 6, 7}) {
    small_.answer(channelCommand(1, channel, "RATE?"), "148.148");
    small_.answer(channelCommand(7, channel, "RATE?"), "148.148");
  }
  const Error error = base.scan();
  ASSERT_FALSE(error) << error.message;
  ASSERT_EQ(base.info().sensors.size(), 16U);
  EXPECT_TRUE(base.info().sensors[0].is_on);
  EXPECT_DOUBLE_EQ(base.info().sensors[0].channels[0].gain, 300.0);
  EXPECT_NEAR(base.info().sensors[0].channels[1].rate, 148.1, 0.1);
  EXPECT_FALSE(base.info().sensors[1].is_paired);
  EXPECT_EQ(base.info().sensors[6].number, 7);
}

TEST_F(BaseTest, APersonPairsASensor)
{
  small_.answer("SENSOR 3 PAIR", "PAIR INITIATED, PRESS AND HOLD SENSOR BUTTON TO COMPLETE PAIR");
  ASSERT_FALSE(port_.open(settings_, true));
  Base base(port_, settings_);
  auto person = std::async(std::launch::async, [this] {
    std::this_thread::sleep_for(milliseconds(200));
    small_.say("SENSOR 3 PAIR COMPLETE");
  });
  const Error error = base.pair(3, milliseconds(2000), false);
  EXPECT_FALSE(error) << error.message;

  EXPECT_EQ(base.pair(3, milliseconds(50), false).code, ErrorCode::NOT_PAIRED);
  EXPECT_EQ(base.pair(7, milliseconds(50), false).code, ErrorCode::PLACE_TAKEN);
  EXPECT_EQ(small_.asked("SENSOR 7 PAIR"), 0U);
  EXPECT_EQ(base.pair(7, milliseconds(50), true).code, ErrorCode::WRONG_ANSWER);
  EXPECT_EQ(small_.asked("SENSOR 7 PAIR"), 1U);
}

}  // namespace
}  // namespace delsys_trignosdk_client::test
