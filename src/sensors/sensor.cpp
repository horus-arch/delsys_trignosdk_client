/**
 * @file sensor.cpp
 * @brief One Trigno: from the numbers of the base to its finished values.
 */

#include "sensors/sensor.hpp"

#include <optional>
#include <vector>

namespace delsys_trignosdk_client
{
namespace
{

/**
 * @brief Checks if all numbers of a sensor are 0 in one radio frame.
 * @param table The numbers of the port.
 * @param columns Those of the sensor.
 * @return True when they are, or when it has none.
 */
bool isAllZero(const Table & table, const Columns & columns)
{
  for (std::size_t row = 0; row < table.rows; ++row) {
    for (std::size_t i = 0; i < columns.count; ++i) {
      if (table.at(row, columns.first + i) != 0.0) {
        return false;
      }
    }
  }
  return true;
}

/**
 * @brief Reads one column.
 * @param table The numbers of the port.
 * @param column The column.
 * @param scale To the unit that is wanted.
 * @param is_lost True: gives only NaN.
 * @return The values of one radio frame.
 */
std::vector<double> readColumn(const Table & table, std::size_t column, double scale, bool is_lost)
{
  std::vector<double> values(table.rows, kNaN);
  for (std::size_t row = 0; row < table.rows && !is_lost; ++row) {
    values[row] = table.at(row, column) * scale;
  }
  return values;
}

/**
 * @brief Reads three axes.
 * @param table The numbers of the port.
 * @param row The moment.
 * @param axes Where they are; nothing: the sensor does not have them.
 * @return The values; NaN when it does not have them.
 */
Vector3 readAxes(const Table & table, std::size_t row, const std::optional<Axes> & axes)
{
  Vector3 vector{kNaN, kNaN, kNaN};
  for (std::size_t i = 0; axes && i < vector.size(); ++i) {
    vector[i] = table.at(row, axes->first + i) * axes->scale;
  }
  return vector;
}

}  // namespace

Sensor::Sensor(
  const Settings & settings, std::size_t index, const SensorLayout & layout, double rate)
: settings_(settings),
  index_(index),
  layout_(layout),
  chips_(
    "sensor " + settings.sensors.at(index).name, hasGyroscope(),
    layout.acceleration ? settings.filter : Filter::NONE, settings.magnetometer, rate),
  counted_(Port::EMG)
{
  const auto & [emg, aux] = layout.ports;
  if (emg.count == 0 || (!emg.shows_loss && aux.count > 0 && aux.shows_loss)) {
    counted_ = Port::AUX;
  }
}

/* -- The values -------------------------------------------------------------------------------- */

void Sensor::take(Port port, const Table & table)
{
  const auto i = static_cast<std::size_t>(port);
  const Columns & columns = layout_.ports[i];
  is_lost_[i] = !layout_.is_on || (columns.shows_loss && isAllZero(table, columns));
  if (port == counted_ && !is_lost_[i]) {
    ++received_;
    last_seen_ = table.arrival;
    rate_.add(table.arrival, 1);
  }
}

void Sensor::addEmg(const Table & table, Emg & emg) const
{
  for (std::size_t i = 0; i < layout_.emg_scales.size(); ++i) {
    const std::size_t column = layout_.ports[0].first + i;
    emg.channels.push_back(
      {index_, i, readColumn(table, column, layout_.emg_scales[i], is_lost_[0])});
  }
}

void Sensor::addOthers(Port port, const Table & table, Others & others) const
{
  const auto i = static_cast<std::size_t>(port);
  for (const OtherColumn & other : layout_.others[i]) {
    others.channels.push_back(
      {index_, other.channel, other.kind,
       readColumn(table, other.column, other.scale, is_lost_[i])});
  }
}

void Sensor::addInertial(const Table & table, std::size_t row, InertialFrame & inertial)
{
  if (!settings_.inertial || !layout_.isInertial()) {
    return;
  }
  InertialSample & values = inertial.sensors.emplace_back();
  values.sensor = index_;
  if (is_lost_[1]) {
    return; /* the number of the next one shows how many are lost */
  }
  values.acceleration = readAxes(table, row, layout_.acceleration);
  values.angular_velocity = readAxes(table, row, layout_.angular_velocity);
  values.magnetic_field = readAxes(table, row, layout_.magnetic_field);
  chips_.finish(table.counter * table.rows + row, values);
  for (std::size_t i = 0; layout_.orientation && i < values.orientation.size(); ++i) {
    values.orientation[i] = table.at(row, *layout_.orientation + i);
  }
}

}  // namespace delsys_trignosdk_client
