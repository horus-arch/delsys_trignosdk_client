/**
 * @file settings_test.cpp
 * @brief Settings that are not possible are refused with their name.
 */

#include <gtest/gtest.h>

#include <string>

#include "delsys_trignosdk_client/types.hpp"

namespace delsys_trignosdk_client
{
namespace
{

using std::chrono::milliseconds;

/** @brief Settings with an address and two sensors. */
Settings good()
{
  Settings settings;
  settings.address = "192.168.1.10";
  settings.sensors.resize(2);
  settings.sensors[0].name = "right_thigh";
  settings.sensors[0].number = 1;
  settings.sensors[1].name = "right_shank";
  settings.sensors[1].number = 16;
  return settings;
}

TEST(Settings, TheDefaultsArePossibleWithAnAddress)
{
  EXPECT_FALSE(check(good()));
  Settings settings;
  settings.address = "192.168.1.10";
  EXPECT_FALSE(check(settings)) << "scan() needs no sensor";
}

TEST(Settings, AWrongOneIsNamed)
{
  const auto refuses = [](auto change, const std::string & name) {
    Settings settings = good();
    change(settings);
    const Error error = check(settings);
    EXPECT_EQ(error.code, ErrorCode::BAD_SETTINGS) << name;
    EXPECT_EQ(error.message.rfind(name, 0), 0U) << error.message;
  };
  refuses([](Settings & s) { s.address.clear(); }, "address must be");
  refuses([](Settings & s) { s.command_port = 0; }, "command_port must be");
  refuses([](Settings & s) { s.emg_port = 70000; }, "emg_port must be");
  refuses([](Settings & s) { s.aux_port = -1; }, "aux_port must be");
  refuses([](Settings & s) { s.connect_timeout = milliseconds(0); }, "connect_timeout must be");
  refuses([](Settings & s) { s.first_index = 2; }, "first_index must be");
  refuses([](Settings & s) { s.lost_timeout = milliseconds(0); }, "lost_timeout must be");
  refuses(
    [](Settings & s) {
      s.magnetometer = true;
      s.filter = Filter::COMPLEMENTARY;
    },
    "magnetometer needs the filter");
  refuses(
    [](Settings & s) { s.calibration_duration = milliseconds(100); }, "calibration_duration must");
  refuses([](Settings & s) { s.critical = {"head"}; }, "critical must be");
  refuses([](Settings & s) { s.critical = {"none", "right_shank"}; }, "critical must be");
  refuses([](Settings & s) { s.critical.clear(); }, "critical must be");
}

TEST(Settings, SomeOfTheSensorsCanBeCritical)
{
  Settings settings = good();
  settings.critical = {"right_shank"};
  EXPECT_FALSE(check(settings));
  settings.critical = {"none"};
  EXPECT_FALSE(check(settings));
}

TEST(Settings, AWrongSensorIsNamed)
{
  const auto refuses = [](auto change, const std::string & word) {
    Settings settings = good();
    change(settings.sensors[1]);
    const Error error = check(settings);
    EXPECT_EQ(error.code, ErrorCode::BAD_SETTINGS) << word;
    EXPECT_NE(error.message.find(word), std::string::npos) << error.message;
  };
  refuses([](SensorSettings & s) { s.name.clear(); }, "needs a name");
  refuses([](SensorSettings & s) { s.name = "right_thigh"; }, "right_thigh is there twice");
  refuses([](SensorSettings & s) { s.number = 0; }, "right_shank must be its place");
  refuses([](SensorSettings & s) { s.number = 17; }, "right_shank must be its place");
  refuses([](SensorSettings & s) { s.number = 1; }, "number 1 is there twice");
  refuses([](SensorSettings & s) { s.mode = -2; }, "mode of right_shank");
}

}  // namespace
}  // namespace delsys_trignosdk_client
