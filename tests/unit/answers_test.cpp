/**
 * @file answers_test.cpp
 * @brief The words of the Trigno SDK, as the manual shows them.
 */

#include "connection/answers.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <string>

namespace delsys_trignosdk_client
{
namespace
{

TEST(Answers, AQuestionIsWrittenAsInTheManual)
{
  EXPECT_EQ(sensorCommand(1, "TYPE?"), "SENSOR 1 TYPE?");
  EXPECT_EQ(channelCommand(16, 2, "UNITS?"), "SENSOR 16 CHANNEL 2 UNITS?");
}

TEST(Answers, ARefusalIsKnown)
{
  EXPECT_TRUE(isRefusal("INVALID COMMAND"));
  EXPECT_TRUE(isRefusal("CANNOT COMPLETE"));
  EXPECT_FALSE(isRefusal("OK"));
}

TEST(Answers, YesAndNoAreWordsOfTheirOwn)
{
  EXPECT_EQ(yesOrNo("YES"), true);
  EXPECT_EQ(yesOrNo("no"), false);
  EXPECT_EQ(yesOrNo("UPSAMPLING OFF"), false);
  EXPECT_EQ(yesOrNo("NONE"), std::nullopt);
  EXPECT_EQ(yesOrNo("DONE"), std::nullopt);
}

TEST(Answers, ANumberIsNothingElse)
{
  EXPECT_EQ(number("0.0135"), 0.0135);
  EXPECT_EQ(number(" 1777,75\r"), 1777.75) << "Windows can write a comma";
  EXPECT_EQ(number("17"), 17.0);
  for (const char * const wrong : {"", "SID-1234", "26 samples", "1.2.3", "nan"}) {
    EXPECT_EQ(number(wrong), std::nullopt) << wrong;
  }
}

TEST(Answers, TheModeIsFoundInAllItsWords)
{
  EXPECT_EQ(modeNumber("64"), 64);
  EXPECT_EQ(modeNumber("MODE 1 (1.5g)"), 1);
  EXPECT_EQ(modeNumber("Sensor 1 set to MODE 2"), 2);
  EXPECT_EQ(modeNumber("no mode"), std::nullopt);
}

TEST(Answers, EachTriggerHasItsState)
{
  EXPECT_EQ(triggerState("START ON STOP OFF", "START"), true);
  EXPECT_EQ(triggerState("START ON STOP OFF", "STOP"), false);
  EXPECT_EQ(triggerState("START", "START"), std::nullopt);
  EXPECT_EQ(triggerState("", "STOP"), std::nullopt);
}

TEST(Answers, AUnitIsKnownOrNot)
{
  EXPECT_EQ(unitOf("Volts")->quantity, Quantity::VOLTAGE);
  EXPECT_DOUBLE_EQ(unitOf("mV")->scale, 1e-3);
  EXPECT_DOUBLE_EQ(unitOf("g")->scale, 9.80665);
  EXPECT_EQ(unitOf("deg/s")->quantity, Quantity::ANGULAR_VELOCITY);
  EXPECT_DOUBLE_EQ(unitOf("deg/s")->scale * 180.0, M_PI);
  EXPECT_EQ(unitOf("?/s")->quantity, Quantity::ANGULAR_VELOCITY);
  EXPECT_DOUBLE_EQ(unitOf("uT")->scale, 1e-6);
  EXPECT_FALSE(unitOf("furlongs"));
  EXPECT_FALSE(unitOf(""));
}

TEST(Answers, ASensorHasANumberOrALetter)
{
  EXPECT_STREQ(sensorType("14").name, "Trigno Avanti");
  EXPECT_STREQ(sensorType("O").name, "Trigno Avanti");
  EXPECT_EQ(sensorType("20").kind, ChannelKind::FOOT_SWITCH);
  EXPECT_TRUE(sensorType("20").can_rest);
  EXPECT_EQ(sensorType("99").number, -1);
  EXPECT_EQ(sensorType("99").kind, ChannelKind::EMG);
}

}  // namespace
}  // namespace delsys_trignosdk_client
