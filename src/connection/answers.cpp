/**
 * @file answers.cpp
 * @brief The words of the Trigno SDK: how a question is written, and what an answer means.
 */

#include "connection/answers.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <sstream>
#include <system_error>

namespace delsys_trignosdk_client
{
namespace
{

constexpr double kGravity = 9.80665;        /**< one g [m/s^2] */
constexpr double kDegree = M_PI / 180.0;    /**< one degree [rad] */
constexpr const char * kSpaces = " \t\r\n"; /**< they do not count at the ends */

/** @brief The table of the manual. The numbers that are missing here are missing there too. */
constexpr SensorType kTypes[] = {
  {0, 'A', "Trigno Legacy", ChannelKind::EMG, false},
  {1, 'B', "Trigno Spring Contact", ChannelKind::EMG, false},
  {2, 'C', "Trigno Snap Lead", ChannelKind::EMG, false},
  {3, 'D', "Trigno Standard", ChannelKind::EMG, false},
  {4, 'E', "Trigno FSR", ChannelKind::FOOT_SWITCH, true},
  {5, 'F', "Trigno EKG", ChannelKind::EKG, false},
  {6, 'G', "Trigno Load Cell", ChannelKind::LOAD, false},
  {7, 'H', "Trigno Goniometer", ChannelKind::ANGLE, false},
  {9, 'J', "Trigno Mini", ChannelKind::EMG, false},
  {10, 'K', "Trigno Analog Input", ChannelKind::ANALOG, false},
  {11, 'L', "Trigno IM", ChannelKind::EMG, false},
  {12, 'M', "Trigno DR", ChannelKind::EMG, false},
  {13, 'N', "Trigno Trigger", ChannelKind::TRIGGER, true},
  {14, 'O', "Trigno Avanti", ChannelKind::EMG, false},
  {16, 'Q', "Trigno Quattro", ChannelKind::EMG, false},
  {17, 'R', "Trigno Galileo", ChannelKind::EMG, false},
  {18, 0, "Trigno Avanti Snap", ChannelKind::EMG, false},
  {19, 0, "Trigno Avanti Spring Contact", ChannelKind::EMG, false},
  {20, 0, "Trigno Avanti FSR", ChannelKind::FOOT_SWITCH, true},
  {21, 0, "Trigno Avanti EKG", ChannelKind::EKG, false},
  {22, 0, "Trigno Avanti Load Cell", ChannelKind::LOAD, false},
  {23, 0, "Trigno Avanti Goniometer", ChannelKind::ANGLE, false},
  {24, 0, "Trigno Avanti Mini", ChannelKind::EMG, false},
  {25, 0, "Trigno Avanti Analog", ChannelKind::ANALOG, false},
  {27, 0, "Trigno Duo", ChannelKind::EMG, false},
};

/** @brief The words for one unit. */
struct UnitWord
{
  const char * word{nullptr}; /**< in small letters, without spaces, points and brackets */
  Unit unit;                  /**< what it means */
};

/**
 * @brief The words for the units. The manual only shows "Volts", the others are usual. A real base
 * writes a degree sign as "?".
 */
constexpr UnitWord kUnits[] = {
  {"v", {Quantity::VOLTAGE, 1.0}},
  {"volt", {Quantity::VOLTAGE, 1.0}},
  {"volts", {Quantity::VOLTAGE, 1.0}},
  {"mv", {Quantity::VOLTAGE, 1e-3}},
  {"millivolt", {Quantity::VOLTAGE, 1e-3}},
  {"millivolts", {Quantity::VOLTAGE, 1e-3}},
  {"uv", {Quantity::VOLTAGE, 1e-6}},
  {"\xC2\xB5v", {Quantity::VOLTAGE, 1e-6}},
  {"microvolts", {Quantity::VOLTAGE, 1e-6}},
  {"g", {Quantity::ACCELERATION, kGravity}},
  {"gs", {Quantity::ACCELERATION, kGravity}},
  {"g's", {Quantity::ACCELERATION, kGravity}},
  {"m/s^2", {Quantity::ACCELERATION, 1.0}},
  {"m/s2", {Quantity::ACCELERATION, 1.0}},
  {"dps", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"deg/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"deg/sec", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degs/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degs/sec", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degree/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degrees/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degrees/sec", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degrees/second", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"degreespersecond", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"\xC2\xB0/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"\xB0/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"?/s", {Quantity::ANGULAR_VELOCITY, kDegree}},
  {"rad/s", {Quantity::ANGULAR_VELOCITY, 1.0}},
  {"ut", {Quantity::MAGNETIC_FIELD, 1e-6}},
  {"\xC2\xB5t", {Quantity::MAGNETIC_FIELD, 1e-6}},
  {"microtesla", {Quantity::MAGNETIC_FIELD, 1e-6}},
  {"microteslas", {Quantity::MAGNETIC_FIELD, 1e-6}},
  {"gauss", {Quantity::MAGNETIC_FIELD, 1e-4}},
  {"q", {Quantity::ORIENTATION, 1.0}},
};

/**
 * @brief Takes the spaces away from both ends.
 * @param text The text.
 * @return The text without them.
 */
std::string trimmed(const std::string & text)
{
  const std::size_t first = text.find_first_not_of(kSpaces);
  return first == std::string::npos
           ? std::string()
           : text.substr(first, text.find_last_not_of(kSpaces) - first + 1);
}

/**
 * @brief Makes a letter large.
 * @param letter The letter.
 * @return The large letter. What is no letter stays.
 */
char large(char letter)
{
  return static_cast<char>(std::toupper(static_cast<unsigned char>(letter)));
}

}  // namespace

std::string sensorCommand(int number, const std::string & what)
{
  return "SENSOR " + std::to_string(number) + " " + what;
}

std::string channelCommand(int number, int channel, const std::string & what)
{
  return sensorCommand(number, "CHANNEL " + std::to_string(channel) + " " + what);
}

bool hasWord(const std::string & text, const std::string & word)
{
  std::string current;
  for (const char letter : text + " ") {
    if (std::isalnum(static_cast<unsigned char>(letter)) != 0) {
      current += large(letter);
    } else if (current == word) {
      return true;
    } else {
      current.clear();
    }
  }
  return false;
}

bool isRefusal(const std::string & answer)
{
  return hasWord(answer, "INVALID") || hasWord(answer, "CANNOT");
}

std::optional<bool> yesOrNo(const std::string & answer)
{
  if (hasWord(answer, "YES") || hasWord(answer, "ON")) {
    return true;
  }
  if (hasWord(answer, "NO") || hasWord(answer, "OFF")) {
    return false;
  }
  return std::nullopt;
}

std::optional<double> number(const std::string & answer)
{
  std::string text = trimmed(answer);
  std::replace(text.begin(), text.end(), ',', '.');
  double value = 0.0;
  const char * const end = text.data() + text.size();
  const auto result = std::from_chars(text.data(), end, value);
  const bool is_number = result.ec == std::errc() && result.ptr == end && std::isfinite(value);
  return is_number ? std::optional<double>(value) : std::nullopt;
}

std::optional<int> modeNumber(const std::string & answer)
{
  std::string text;
  std::transform(answer.begin(), answer.end(), std::back_inserter(text), large);
  const std::size_t word = text.rfind("MODE");
  const std::size_t first = text.find_first_of("0123456789", word == std::string::npos ? 0 : word);
  int value = 0;
  if (first == std::string::npos) {
    return std::nullopt;
  }
  const auto result = std::from_chars(text.data() + first, text.data() + text.size(), value);
  return result.ec == std::errc() ? std::optional<int>(value) : std::nullopt;
}

std::optional<bool> triggerState(const std::string & answer, const std::string & which)
{
  std::istringstream words(answer);
  std::string next;
  while (words >> next) {
    if (hasWord(next, which)) {
      return words >> next ? yesOrNo(next) : std::nullopt;
    }
  }
  return std::nullopt;
}

std::optional<Unit> unitOf(const std::string & answer)
{
  std::string word;
  for (const char letter : answer) {
    if (std::string(" \t\r\n.()").find(letter) == std::string::npos) {
      word += static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
    }
  }
  const auto * const found = std::find_if(
    std::begin(kUnits), std::end(kUnits),
    [&word](const UnitWord & unit) { return word == unit.word; });
  return found == std::end(kUnits) ? std::nullopt : std::optional<Unit>(found->unit);
}

SensorType sensorType(const std::string & answer)
{
  const std::string text = trimmed(answer);
  const std::optional<double> value = number(text);
  const auto * const found =
    std::find_if(std::begin(kTypes), std::end(kTypes), [&](const SensorType & type) {
      return value ? *value == type.number : text.size() == 1 && large(text[0]) == type.letter;
    });
  return found == std::end(kTypes) ? SensorType{-1, 0, "unknown", ChannelKind::EMG, false} : *found;
}

}  // namespace delsys_trignosdk_client
