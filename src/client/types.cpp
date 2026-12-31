/**
 * @file types.cpp
 * @brief The check of the settings.
 */

#include "delsys_trignosdk_client/types.hpp"

#include <set>
#include <utility>

#include "client/critical.hpp"

namespace delsys_trignosdk_client
{
namespace
{

using std::chrono::milliseconds;

constexpr int kLastPort = 65535; /**< of TCP */

/**
 * @brief Makes the error of a setting.
 * @param text Its name, and what is possible.
 * @return The error.
 */
Error bad(std::string text)
{
  return {ErrorCode::BAD_SETTINGS, std::move(text)};
}

/**
 * @brief Checks the list of sensors.
 * @param sensors The list.
 * @return An error, or nothing.
 */
Error checkSensors(const std::vector<SensorSettings> & sensors)
{
  std::set<std::string> names;
  std::set<int> numbers;
  for (const SensorSettings & sensor : sensors) {
    if (sensor.name.empty()) {
      return bad("sensors: each sensor needs a name.");
    }
    if (sensor.number < 1 || sensor.number > kPlaces) {
      return bad(
        "sensors: the number of " + sensor.name +
        " must be its place in the Trigno Control Utility, 1 to 16.");
    }
    if (sensor.mode < -1) {
      return bad(
        "sensors: the mode of " + sensor.name + " must be one of the manual, or -1 to keep it.");
    }
    if (!names.insert(sensor.name).second) {
      return bad("sensors: the name " + sensor.name + " is there twice.");
    }
    if (!numbers.insert(sensor.number).second) {
      return bad("sensors: the number " + std::to_string(sensor.number) + " is there twice.");
    }
  }
  return {};
}

/**
 * @brief Checks how the base is reached, and what it does.
 * @param settings The settings.
 * @return An error, or nothing.
 */
Error checkBase(const Settings & settings)
{
  if (settings.address.empty()) {
    return bad(
      "address must be the one of the computer with the Trigno Control Utility, as 192.168.1.10.");
  }
  const std::pair<const char *, int> ports[] = {
    {"command_port", settings.command_port},
    {"emg_port", settings.emg_port},
    {"aux_port", settings.aux_port}};
  for (const auto & [name, port] : ports) {
    if (port < 1 || port > kLastPort) {
      return bad(std::string(name) + " must be 1 to 65535.");
    }
  }
  if (settings.connect_timeout <= milliseconds(0)) {
    return bad("connect_timeout must be more than 0.");
  }
  if (settings.lost_timeout <= milliseconds(0)) {
    return bad("lost_timeout must be more than 0.");
  }
  if (
    settings.calibration_duration < milliseconds(500) ||
    settings.calibration_duration > milliseconds(30000)) {
    return bad("calibration_duration must be 0.5 to 30 s.");
  }
  if (settings.magnetometer && settings.filter == Filter::COMPLEMENTARY) {
    return bad("magnetometer needs the filter VQF.");
  }
  if (settings.first_index < -1 || settings.first_index > 1) {
    return bad("first_index must be 0 or 1, or -1 to find it out.");
  }
  return {};
}

}  // namespace

Error check(const Settings & settings)
{
  std::vector<std::string> names;
  for (const SensorSettings & sensor : settings.sensors) {
    names.push_back(sensor.name);
  }
  Error error = checkBase(settings);
  error = error ? error : checkSensors(settings.sensors);
  return error ? error : checkCritical(settings.critical, names);
}

}  // namespace delsys_trignosdk_client
