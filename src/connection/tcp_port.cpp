/**
 * @file tcp_port.cpp
 * @brief The connections to the Trigno Control Utility.
 */

#include "connection/tcp_port.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>

#include <asio/buffer.hpp>
#include <asio/ip/address.hpp>
#include <asio/write.hpp>

namespace delsys_trignosdk_client
{
namespace
{

constexpr std::chrono::milliseconds kLongestWait{100}; /**< then is_done is asked again */
constexpr std::size_t kBufferSize = 65536;             /**< for one read */

}  // namespace

bool Network::wait(Clock::time_point until, const std::function<bool()> & is_done)
{
  while (!is_done()) {
    const Clock::time_point now = Clock::now();
    if (now >= until) {
      return false;
    }
    io_.run_one_until(std::min(until, now + kLongestWait));
  }
  return true;
}

TcpPort::TcpPort(Network & network) : network_(network), socket_(network.io_), buffer_(kBufferSize)
{
}

Error TcpPort::open(
  const std::string & address, int port, Clock::time_point until,
  const std::function<bool()> & is_cancelled)
{
  close();
  std::error_code code;
  const auto ip = asio::ip::make_address(address, code);
  if (code) {
    return {
      ErrorCode::BAD_SETTINGS, "address is \"" + address + "\". It must be one as 192.168.1.10."};
  }
  is_busy_ = true;
  socket_.async_connect(
    asio::ip::tcp::endpoint(ip, static_cast<std::uint16_t>(port)),
    [this](const std::error_code & result) {
      is_busy_ = false;
      is_open_ = !result;
      code_ = result;
    });
  const bool is_done = network_.wait(until, [&] { return !is_busy_ || is_cancelled(); });
  if (is_open_) {
    std::error_code ignored; /* it only sends a question a little later */
    socket_.set_option(asio::ip::tcp::no_delay(true), ignored);
    listen();
    return {};
  }
  if (is_done && is_cancelled()) {
    close();
    return {ErrorCode::CANCELLED, "disconnect() was called."};
  }
  const std::string why = is_done ? reason() : "no answer";
  close();
  return {
    ErrorCode::NOT_FOUND, "No Trigno Control Utility at " + address + ", port " +
                            std::to_string(port) + " (" + why +
                            "). Is it open on that computer? Does its firewall block it?"};
}

void TcpPort::close()
{
  std::error_code ignored;
  socket_.close(ignored);
  while (is_busy_) { /* asio must let go of the members */
    network_.io_.run_one();
  }
  is_open_ = false;
  arrived_.clear();
}

void TcpPort::write(const std::string & text)
{
  if (!is_open_) {
    return;
  }
  asio::write(socket_, asio::buffer(text), code_);
  is_open_ = !code_;
}

Bytes TcpPort::take()
{
  return std::exchange(arrived_, {});
}

void TcpPort::listen()
{
  is_busy_ = true;
  socket_.async_read_some(
    asio::buffer(buffer_), [this](const std::error_code & result, std::size_t size) {
      is_busy_ = false;
      if (result) {
        code_ = result;
        is_open_ = false;
        return;
      }
      arrival_ = Clock::now();
      arrived_.insert(
        arrived_.end(), buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(size));
      listen();
    });
}

}  // namespace delsys_trignosdk_client
