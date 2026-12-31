/**
 * @file layout.hpp
 * @brief Where the values of each sensor are in the data. The base says it, see Base.
 *
 * The base sends rows of numbers on two ports: rows of 16 on the EMG port, one for each place, and
 * rows of 144 on the AUX port, nine for each place. All sensors are in the same rows.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "delsys_trignosdk_client/types.hpp"

namespace delsys_trignosdk_client
{

/** @brief The two ports with data. */
enum class Port : std::uint8_t
{
  EMG, /**< the EMG, and the first channel of a sensor that measures something else */
  AUX, /**< all the rest */
};

inline constexpr std::size_t kPorts = 2;                            /**< one for each Port */
inline constexpr std::array<std::size_t, kPorts> kColumns{16, 144}; /**< numbers in a row */
inline constexpr int kAuxPerPlace = 9; /**< columns that a place has on the AUX port */

/** @brief The columns of one sensor on one port. They are side by side. */
struct Columns
{
  std::size_t first{0}; /**< the first one, from 0 on */
  std::size_t count{0};
  /** @brief All of them are 0 only when the radio has lost the data, and never for another reason. */
  bool shows_loss{true};
};

/** @brief The x, y and z axes of one part of the inertial sensor. */
struct Axes
{
  std::size_t first{0}; /**< column of x; y and z follow */
  double scale{1.0};    /**< to SI units */
};

/** @brief One channel for Others. */
struct OtherColumn
{
  std::size_t channel{0}; /**< its place in SensorInfo::channels */
  ChannelKind kind{ChannelKind::OTHER};
  std::size_t column{0};
  double scale{1.0}; /**< to V, when it is a voltage */
};

/** @brief Where the values of one sensor are. */
struct SensorLayout
{
  bool is_on{false};                      /**< false: it has none */
  std::array<Columns, kPorts> ports;      /**< all its columns, for each Port */
  std::vector<double> emg_scales;         /**< raw EMG, from ports[EMG].first on: to V */
  std::optional<Axes> acceleration;       /**< on the AUX port; nothing: not in this mode */
  std::optional<Axes> angular_velocity;   /**< the same */
  std::optional<Axes> magnetic_field;     /**< the same */
  std::optional<std::size_t> orientation; /**< column of w; x, y and z follow; Filter::DEVICE */
  std::array<std::vector<OtherColumn>, kPorts> others; /**< the rest, for each Port */

  /** @brief True when the sensor gives inertial data. */
  [[nodiscard]] bool isInertial() const
  {
    return acceleration || angular_velocity || magnetic_field || orientation;
  }
};

/** @brief Where all values are. */
struct Layout
{
  double frame_interval{0.0};             /**< time between two radio frames [s] */
  std::array<std::size_t, kPorts> rows{}; /**< rows in one radio frame, for each Port */
  std::vector<SensorLayout> sensors;      /**< in the order of Settings::sensors */

  /**
   * @brief Calculates how fast the rows come.
   * @param port Which port.
   * @return Rows per second [Hz].
   */
  [[nodiscard]] double rate(Port port) const
  {
    return static_cast<double>(rows[static_cast<std::size_t>(port)]) / frame_interval;
  }
};

}  // namespace delsys_trignosdk_client
