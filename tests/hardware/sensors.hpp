/**
 * @file sensors.hpp
 * @brief Chooses the sensors for a test with hardware.
 */

#pragma once

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "delsys_trignosdk_client/client.hpp"

namespace delsys_trignosdk_client::test
{

/**
 * @brief Makes the settings for the sensors of the command, or for all that are on.
 * @param words The address of the Windows computer, and then the places of the sensors.
 * @param settings Gets the address and the sensors. All of them get the default mode.
 * @return False without a sensor: then it has printed why.
 */
inline bool findSensors(const std::vector<std::string> & words, Settings & settings)
{
  if (words.empty()) {
    std::fprintf(stderr, "The address of the Windows computer is missing.\n");
    return false;
  }
  settings.address = words.front();
  std::vector<int> places;
  for (std::size_t i = 1; i < words.size(); ++i) {
    places.push_back(std::atoi(words[i].c_str()));
  }
  if (places.empty()) {
    BaseInfo found;
    Client client;
    if (const Error error = client.scan(settings, found); error) {
      std::fprintf(stderr, "%s\n", error.message.c_str());
      return false;
    }
    for (const SensorInfo & sensor : found.sensors) {
      if (sensor.is_on) {
        places.push_back(sensor.number);
      }
    }
  }
  std::printf("%zu sensors:", places.size());
  for (const int place : places) {
    SensorSettings & sensor = settings.sensors.emplace_back();
    sensor.name = "sensor_" + std::to_string(place);
    sensor.number = place;
    std::printf(" %d", place);
  }
  std::puts("");
  return !places.empty();
}

}  // namespace delsys_trignosdk_client::test
