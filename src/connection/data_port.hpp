/**
 * @file data_port.hpp
 * @brief From the bytes of a data port to the numbers of each radio frame.
 */

#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "connection/tcp_port.hpp"

namespace delsys_trignosdk_client
{

/** @brief The numbers that one port sends for one radio frame. */
struct Table
{
  std::size_t columns{0};     /**< numbers in a row */
  std::size_t rows{0};        /**< one after the other in time */
  std::uint64_t counter{0};   /**< the radio frame, from 0 on */
  Clock::time_point arrival;  /**< when its last byte arrived */
  std::vector<float> numbers; /**< row after row */

  /**
   * @brief Gives one number.
   * @param row Its row.
   * @param column Its column.
   * @return The number.
   */
  [[nodiscard]] double at(std::size_t row, std::size_t column) const
  {
    return numbers[row * columns + column];
  }
};

/**
 * @brief Receives one kind of data. The stream has no marks in it: from its first byte on, only
 * counting tells where a radio frame ends.
 */
class DataPort
{
public:
  /**
   * @brief Makes a port that is closed.
   * @param network What it shares with the other ports; it must live longer.
   * @param columns Numbers in a row.
   */
  DataPort(Network & network, std::size_t columns);

  /**
   * @brief Gives the connection, to open and to close it.
   * @return The connection.
   */
  TcpPort & connection() { return port_; }

  /**
   * @brief Starts to count, before the base starts to send.
   * @param rows Rows in one radio frame; 0: nothing on this port is wanted.
   */
  void begin(std::size_t rows);

  /**
   * @brief Says if there is something new. It does not wait.
   * @return True when bytes have arrived, or when the connection has ended.
   */
  [[nodiscard]] bool hasNews() const { return port_.hasBytes() || !port_.isOpen(); }

  /**
   * @brief Gives the next radio frame.
   * @return Its numbers; nothing when it is not complete.
   */
  std::optional<Table> next();

private:
  TcpPort port_;
  Table frame_;             /**< the size of a radio frame, and the counter of the next one */
  Bytes bytes_;             /**< what is not in a complete one yet */
  std::size_t position_{0}; /**< in bytes_: what is before it was used already */
};

}  // namespace delsys_trignosdk_client
