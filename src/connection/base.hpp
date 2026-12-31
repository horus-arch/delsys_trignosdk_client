/**
 * @file base.hpp
 * @brief The Trigno base: which sensors it has, how they are set up, and where their values are.
 */

#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include "connection/answers.hpp"
#include "connection/command_port.hpp"
#include "sensors/layout.hpp"

namespace delsys_trignosdk_client
{

/** @brief Asks the base, and tells it what to do. The connection must be open. */
class Base
{
public:
  /**
   * @brief Begins to work with a base.
   * @param port The connection; it must live longer.
   * @param settings The settings, checked before.
   */
  Base(CommandPort & port, const Settings & settings);

  /**
   * @brief Gives each sensor of the settings its mode, and finds out where its values are.
   * @return SENSORS_MISSING, WRONG_ANSWER or another error, or nothing.
   */
  Error setUp();

  /**
   * @brief Starts the data.
   * @return An error, or nothing.
   */
  Error start();

  /**
   * @brief Asks for all that the base knows about its 16 places. Nothing is changed.
   * @return An error, or nothing.
   */
  Error scan();

  /**
   * @brief Pairs a sensor to a place, and waits for the person who must press its button.
   * @param number The place.
   * @param duration Longest wait for the person.
   * @param replace True: also when the place has a sensor.
   * @return PLACE_TAKEN, NOT_PAIRED or another error, or nothing.
   */
  Error pair(int number, std::chrono::milliseconds duration, bool replace);

  /**
   * @brief Says where the values are, after setUp().
   * @return The layout.
   */
  [[nodiscard]] const Layout & layout() const { return layout_; }

  /**
   * @brief Says what the base and its sensors are.
   * @return What it has said until now, also after an error.
   */
  [[nodiscard]] const BaseInfo & info() const { return info_; }

  /**
   * @brief Says what a person should know, although setUp() has worked.
   * @return The sentences.
   */
  [[nodiscard]] const std::vector<std::string> & warnings() const { return warnings_; }

private:
  /* -- Questions, for one place -- */

  /**
   * @brief Asks for the versions and the serial number of the base.
   * @return An error, or nothing.
   */
  Error askBase();

  /**
   * @brief Asks how many rows a radio frame has.
   * @return An error, or nothing.
   */
  Error askRates();

  /**
   * @brief Asks if a place has a sensor, if it is on, and which one it is.
   * @param info Has the number of the place; gets the answers.
   * @return An error, or nothing.
   */
  Error askSensor(SensorInfo & info);

  /**
   * @brief Asks for the mode, the range and the filter of a sensor.
   * @param info Gets the answers.
   * @return An error, or nothing.
   */
  Error askMode(SensorInfo & info);

  /**
   * @brief Asks for each channel of a sensor.
   * @param info Gets the channels.
   * @param emg_count Gets how many of them are on the EMG port: they are the first ones.
   * @param with_all True: also what only a person wants to know.
   * @return An error, or nothing.
   */
  Error askChannels(SensorInfo & info, int & emg_count, bool with_all);

  /**
   * @brief Asks how fast a channel is measured.
   * @param number The place of the sensor.
   * @param channel The channel, from 1 on.
   * @param rate Gets the rate [Hz].
   * @return An error, or nothing.
   */
  Error askRate(int number, int channel, double & rate);

  /* -- Parts of setUp() -- */

  /**
   * @brief Prepares the base: no data, no old settings.
   * @return An error, or nothing.
   */
  Error prepare();

  /**
   * @brief Turns the triggers on or off.
   * @return An error, or nothing.
   */
  Error setTriggers();

  /**
   * @brief Gives a sensor its mode.
   * @param sensor Its settings.
   * @return An error, or nothing.
   */
  Error setMode(const SensorSettings & sensor);

  /**
   * @brief Finds out if the base counts its columns from 0 or from 1. The manual says both.
   * @return An error, or nothing.
   */
  Error findFirstIndex();

  /**
   * @brief Finds out where the values of a sensor are.
   * @param index The place of the sensor in the settings.
   * @return An error, or nothing.
   */
  Error locate(std::size_t index);

  /**
   * @brief Sorts a channel of the EMG port: raw EMG, or something else.
   * @param index The place of the sensor in the settings.
   * @param channel The channel, from 0 on.
   * @return An error, or nothing.
   */
  Error sortEmg(std::size_t index, std::size_t channel);

  /**
   * @brief Sorts the channels of the AUX port: inertial data, or something else.
   * @param index The place of the sensor in the settings.
   */
  void sortAux(std::size_t index);

  /**
   * @brief Finds what is strange, but no error.
   * @param index The place of the sensor in the settings.
   */
  void findWarnings(std::size_t index);

  CommandPort & port_;
  Settings settings_;
  Layout layout_;
  BaseInfo info_;
  std::vector<std::string> warnings_;
  std::array<SensorType, kPlaces + 1> types_{}; /**< of the sensor at each place, from 1 on */
  int first_index_{0};                          /**< STARTINDEX of the first place */
  std::string rate_word_{"RATE?"}; /**< the one of its two names that this base knows */
};

}  // namespace delsys_trignosdk_client
