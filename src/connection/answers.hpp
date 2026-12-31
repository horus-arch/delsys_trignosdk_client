/**
 * @file answers.hpp
 * @brief The words of the Trigno SDK: how a question is written, and what an answer means.
 *
 * They come from its manual, MAN-025-3-5. Where it shows two ways to write something, both are
 * understood.
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "delsys_trignosdk_client/types.hpp"

namespace delsys_trignosdk_client
{

/** @brief What a unit is for. */
enum class Quantity : std::uint8_t
{
  VOLTAGE,
  ACCELERATION,
  ANGULAR_VELOCITY,
  MAGNETIC_FIELD,
  ORIENTATION
};

/** @brief The unit of a channel. */
struct Unit
{
  Quantity quantity{Quantity::VOLTAGE}; /**< what it is for */
  double scale{1.0}; /**< from it to V, m/s^2, rad/s or T; 1 for an orientation */
};

/** @brief One kind of sensor, from the table in section 7 of the manual. */
struct SensorType
{
  int number;        /**< its number; -1: the manual does not have it */
  char letter;       /**< its letter, an older name; 0: it has none */
  const char * name; /**< as "Trigno Avanti" */
  ChannelKind kind;  /**< what its electrodes or its adapter measure */
  bool can_rest;     /**< it can show 0 for a long time: then nobody sees what the radio loses */
};

/**
 * @brief Writes a question or a command for one sensor.
 * @param number The place of the sensor, 1 to 16.
 * @param what As `TYPE?`.
 * @return The text.
 */
std::string sensorCommand(int number, const std::string & what);

/**
 * @brief Writes a question for one channel of a sensor.
 * @param number The place of the sensor, 1 to 16.
 * @param channel The channel, from 1 on: first those for EMG, then the others.
 * @param what As `UNITS?`.
 * @return The text.
 */
std::string channelCommand(int number, int channel, const std::string & what);

/**
 * @brief Looks for a word in a text.
 * @param text The text.
 * @param word The word in capital letters. In the text it can have small ones.
 * @return True when it is there, and not only as a part of another word.
 */
bool hasWord(const std::string & text, const std::string & word);

/**
 * @brief Says if the base does not do what it was told.
 * @param answer The answer.
 * @return True for `INVALID COMMAND` and `CANNOT COMPLETE`.
 */
bool isRefusal(const std::string & answer);

/**
 * @brief Reads a yes or a no.
 * @param answer The answer, with YES, NO, ON or OFF in it.
 * @return Nothing when none of them is.
 */
std::optional<bool> yesOrNo(const std::string & answer);

/**
 * @brief Reads a number.
 * @param answer The answer: a number and nothing else. A comma counts as a point.
 * @return Nothing when it is something else.
 */
std::optional<double> number(const std::string & answer);

/**
 * @brief Reads the number of a mode, as in `MODE 1 (1.5g)`.
 * @param answer The answer.
 * @return Nothing when there is none.
 */
std::optional<int> modeNumber(const std::string & answer);

/**
 * @brief Reads one half of the answer to `TRIGGER?`, which is `START ON STOP OFF`.
 * @param answer The answer.
 * @param which START or STOP.
 * @return True when this trigger is on; nothing when the answer does not say it.
 */
std::optional<bool> triggerState(const std::string & answer, const std::string & which);

/**
 * @brief Reads a unit.
 * @param answer The answer, as `Volts`.
 * @return Nothing when it is not known: it is never guessed.
 */
std::optional<Unit> unitOf(const std::string & answer);

/**
 * @brief Reads the kind of a sensor.
 * @param answer The answer: a number, or a letter.
 * @return The kind; for one that is not in the manual, an unknown one that measures EMG.
 */
SensorType sensorType(const std::string & answer);

}  // namespace delsys_trignosdk_client
