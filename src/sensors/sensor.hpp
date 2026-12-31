/**
 * @file sensor.hpp
 * @brief One Trigno: from the numbers of the base to its finished values.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "connection/data_port.hpp"
#include "sensors/inertial_sensor.hpp"
#include "sensors/layout.hpp"
#include "timing/rate_meter.hpp"

namespace delsys_trignosdk_client
{

/**
 * @brief Calculates the values of one sensor. It needs no other sensor.
 *
 * It is not safe for two threads at once: the client has a mutex for all its sensors.
 */
class Sensor
{
public:
  /**
   * @brief Makes the calculations of one sensor.
   * @param settings The settings, checked before.
   * @param index The place of the sensor in Settings::sensors.
   * @param layout Where its values are.
   * @param rate Moments of the inertial sensor per second; 0: there are none [Hz].
   */
  Sensor(const Settings & settings, std::size_t index, const SensorLayout & layout, double rate);

  /**
   * @brief Takes its numbers of one radio frame. Every radio frame must come here.
   * @param port The port that has sent them.
   * @param table The numbers of all sensors.
   */
  void take(Port port, const Table & table);

  /* -- The values of the radio frame that take() got last -- */

  /**
   * @brief Adds its raw EMG.
   * @param table The numbers of the EMG port.
   * @param emg Gets a channel for each electrode.
   */
  void addEmg(const Table & table, Emg & emg) const;

  /**
   * @brief Calculates its inertial values at one moment, and adds them. Each moment must come here,
   * one after the other.
   * @param table The numbers of the AUX port.
   * @param row The moment.
   * @param inertial Gets the sensor, when it has inertial data and the settings want it.
   */
  void addInertial(const Table & table, std::size_t row, InertialFrame & inertial);

  /**
   * @brief Adds its channels that are something else.
   * @param port The port that has sent them.
   * @param table The numbers of this port.
   * @param others Gets the channels.
   */
  void addOthers(Port port, const Table & table, Others & others) const;

  /* -- Calibration -- */

  /**
   * @brief Says if the sensor has a gyroscope in its mode, and the settings want it.
   * @return True when it can be calibrated.
   */
  [[nodiscard]] bool hasGyroscope() const
  {
    return settings_.inertial && layout_.angular_velocity.has_value();
  }

  /**
   * @brief Gives its inertial chips, for the calibration.
   * @return The chips.
   */
  [[nodiscard]] InertialSensor & chips() { return chips_; }

  /**
   * @brief Gives its inertial chips, to look at the calibration.
   * @return The chips.
   */
  [[nodiscard]] const InertialSensor & chips() const { return chips_; }

  /* -- Counting -- */

  /**
   * @brief Counts its radio frames that arrived.
   * @return The number.
   */
  [[nodiscard]] std::uint64_t received() const { return received_; }

  /**
   * @brief Counts how fast its radio frames arrive.
   * @param now The time.
   * @return Radio frames per second, see RateMeter.
   */
  [[nodiscard]] double rate(Clock::time_point now) const { return rate_.rate(now); }

  /**
   * @brief Says when its last radio frame arrived.
   * @return The time; the default one before the first.
   */
  [[nodiscard]] Clock::time_point lastSeen() const { return last_seen_; }

private:
  Settings settings_;
  std::size_t index_;    /**< see InertialSample::sensor */
  SensorLayout layout_;  /**< where its values are */
  InertialSensor chips_; /**< the calibration, and the filter */

  std::array<bool, kPorts> is_lost_{true, true}; /**< the last radio frame, for each Port */
  Port counted_;                                 /**< the port whose radio frames count */
  std::uint64_t received_{0};
  Clock::time_point last_seen_;
  RateMeter rate_; /**< counts the radio frames */
};

}  // namespace delsys_trignosdk_client
