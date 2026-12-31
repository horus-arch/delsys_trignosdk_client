/**
 * @file tcp_port.hpp
 * @brief The connections to the Trigno Control Utility. The only file that uses asio.
 */

#pragma once

#include <functional>
#include <string>
#include <system_error>

#include "delsys_trignosdk_client/types.hpp"
#include <asio/executor_work_guard.hpp>
#include <asio/io_context.hpp>
#include <asio/ip/tcp.hpp>

namespace delsys_trignosdk_client
{

using Bytes = std::vector<std::uint8_t>; /**< as they come from the network */

/** @brief What several ports share, so that one thread can wait for all of them at once. */
class Network
{
public:
  /**
   * @brief Waits until something is true. The ports send and receive only inside this function.
   * @param until Ends the wait.
   * @param is_done Is asked when a port has news, and each 100 ms.
   * @return False when the time is over.
   */
  bool wait(Clock::time_point until, const std::function<bool()> & is_done);

private:
  friend class TcpPort;

  asio::io_context io_;
  asio::executor_work_guard<asio::io_context::executor_type> guard_{
    io_.get_executor()}; /**< without it, a wait without an open port ends at once */
};

/** @brief One connection. Only one thread may use the ports of a Network at a time. */
class TcpPort
{
public:
  /**
   * @brief Makes a port that is closed.
   * @param network What it shares with the others; it must live longer.
   */
  explicit TcpPort(Network & network);
  ~TcpPort() { close(); }
  TcpPort(const TcpPort &) = delete;
  TcpPort & operator=(const TcpPort &) = delete;
  TcpPort(TcpPort &&) = delete;
  TcpPort & operator=(TcpPort &&) = delete;

  /**
   * @brief Connects.
   * @param address Address of the other computer.
   * @param port The port there.
   * @param until Ends the wait.
   * @param is_cancelled Ends the wait too, when it says true.
   * @return BAD_SETTINGS, NOT_FOUND or CANCELLED, or nothing.
   */
  Error open(
    const std::string & address, int port, Clock::time_point until,
    const std::function<bool()> & is_cancelled);

  /** @brief Ends the connection. What has arrived is lost. */
  void close();

  /**
   * @brief Sends a text. When that fails, the port is closed.
   * @param text The text.
   */
  void write(const std::string & text);

  /**
   * @brief Says if there is a connection.
   * @return True from open() until close(), or until the other side has ended it.
   */
  [[nodiscard]] bool isOpen() const { return is_open_; }

  /**
   * @brief Says if there is something to do.
   * @return True when bytes wait for take().
   */
  [[nodiscard]] bool hasBytes() const { return !arrived_.empty(); }

  /**
   * @brief Gives what has arrived since the last call.
   * @return The bytes.
   */
  Bytes take();

  /**
   * @brief Says when the last bytes arrived.
   * @return The time.
   */
  [[nodiscard]] Clock::time_point arrival() const { return arrival_; }

  /**
   * @brief Says why the connection has ended.
   * @return The words of the system.
   */
  [[nodiscard]] std::string reason() const { return code_.message(); }

private:
  /** @brief Asks asio for the next bytes. */
  void listen();

  Network & network_;
  asio::ip::tcp::socket socket_;
  bool is_open_{false};
  bool is_busy_{false}; /**< asio works with the members of this port */
  std::error_code code_;
  Bytes buffer_;
  Bytes arrived_;
  Clock::time_point arrival_;
};

}  // namespace delsys_trignosdk_client
