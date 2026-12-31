/**
 * @file small_base.hpp
 * @brief What the unit tests connect to: it answers from a table, and sends a few numbers.
 */

#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <future>
#include <map>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "connection/answers.hpp"
#include "delsys_trignosdk_client/types.hpp"
#include "sensors/layout.hpp"
#include <asio/buffer.hpp>
#include <asio/io_context.hpp>
#include <asio/ip/address.hpp>
#include <asio/ip/tcp.hpp>
#include <asio/post.hpp>
#include <asio/read_until.hpp>
#include <asio/steady_timer.hpp>
#include <asio/write.hpp>

namespace delsys_trignosdk_client::test
{

/** @brief Two Avanti sensors in mode 64, at the places 1 and 7, on free ports of this computer. */
class SmallBase
{
public:
  /** @brief Gives the number at a row and a column of a port. */
  using Value = std::function<double(Port port, std::size_t row, std::size_t column)>;

  /** @brief Starts it. */
  SmallBase()
  {
    for (int place = 1; place <= kPlaces; ++place) {
      answers_[sensorCommand(place, "PAIRED?")] = "NO";
    }
    addAvanti(1, 1);
    addAvanti(7, 7);
    for (std::size_t i = 0; i < acceptors_.size(); ++i) {
      accept(i);
    }
    thread_ = std::thread([this] { io_.run(); });
  }

  ~SmallBase()
  {
    io_.stop();
    thread_.join();
  }

  SmallBase(const SmallBase &) = delete;
  SmallBase & operator=(const SmallBase &) = delete;
  SmallBase(SmallBase &&) = delete;
  SmallBase & operator=(SmallBase &&) = delete;

  /** @brief Gives the settings for both sensors, with short waits. */
  Settings settings() const
  {
    Settings settings;
    settings.address = "127.0.0.1";
    settings.command_port = acceptors_[0].local_endpoint().port();
    settings.emg_port = acceptors_[1].local_endpoint().port();
    settings.aux_port = acceptors_[2].local_endpoint().port();
    settings.connect_timeout = std::chrono::milliseconds(1000);
    settings.lost_timeout = std::chrono::milliseconds(200);
    settings.sensors.resize(2);
    settings.sensors[0].name = "right_thigh";
    settings.sensors[0].number = 1;
    settings.sensors[1].name = "right_shank";
    settings.sensors[1].number = 7;
    return settings;
  }

  /** @brief Changes an answer; without one it stays silent. */
  void answer(const std::string & question, const std::string & text)
  {
    const std::lock_guard lock(mutex_);
    answers_[question] = text;
  }

  /** @brief Changes the answers for a sensor in mode 64. STARTINDEX is from 1 on. */
  void addAvanti(int place, int index)
  {
    const std::map<std::string, std::string> own{
      {"PAIRED?", "YES"},
      {"ACTIVE?", "YES"},
      {"TYPE?", "14"},
      {"SERIAL?", "SID-" + std::to_string(1000 + place)},
      {"FIRMWARE?", "40.45"},
      {"MODE?", "MODE 64"},
      {"RANGE?", "HIGH"},
      {"BANDWIDTH?", "NARROW"},
      {"STARTINDEX?", std::to_string(index)},
      {"EMGCHANNELCOUNT?", "1"},
      {"AUXCHANNELCOUNT?", "6"},
      {"CHANNEL 1 UNITS?", "Volts"},
      {"CHANNEL 1 RATE?", "1259.25925925926"},
      {"CHANNEL 2 UNITS?", "g"},
      {"CHANNEL 3 UNITS?", "g"},
      {"CHANNEL 4 UNITS?", "g"},
      {"CHANNEL 5 UNITS?", "deg/s"},
      {"CHANNEL 6 UNITS?", "deg/s"},
      {"CHANNEL 7 UNITS?", "deg/s"},
    };
    const std::lock_guard lock(mutex_);
    for (const auto & [question, text] : own) {
      answers_[sensorCommand(place, question)] = text;
    }
  }

  /** @brief Changes the numbers that it sends. */
  void send(Value value)
  {
    const std::lock_guard lock(mutex_);
    value_ = std::move(value);
  }

  /** @brief Sends data from now on, or no more; START and STOP do it too. */
  void run(bool is_running) { is_running_ = is_running; }

  /** @brief Says something by itself. */
  void say(const std::string & text)
  {
    asio::post(io_, [this, text] { write(0, text + "\r\n\r\n"); });
  }

  /** @brief Ends all connections. */
  void cut()
  {
    asio::post(io_, [this] {
      for (asio::ip::tcp::socket & socket : sockets_) {
        std::error_code ignored;
        socket.close(ignored);
      }
    });
  }

  /** @brief Says how often something was asked. */
  std::size_t asked(const std::string & question) const
  {
    const std::lock_guard lock(mutex_);
    return static_cast<std::size_t>(std::count(asked_.begin(), asked_.end(), question));
  }

  /** @brief The numbers that it sends without send(): both sensors lie flat and still. */
  static double flat(Port port, std::size_t row, std::size_t column)
  {
    if (port == Port::EMG) {
      return column == 0 || column == 6 ? 1e-6 * static_cast<double>(100 * column + row + 1) : 0.0;
    }
    return column == 2 || column == 54 + 2 ? 1.0 : 0.0; /* z of both accelerometers [g] */
  }

private:
  /** @brief Waits for a connection to one of the three ports. */
  void accept(std::size_t i)
  {
    acceptors_[i].async_accept([this, i](std::error_code code, asio::ip::tcp::socket socket) {
      if (code) {
        return;
      }
      sockets_[i] = std::move(socket);
      if (i == 0) {
        text_.clear();
        write(0, "Delsys Trigno System Digital Protocol Version 3.6.0\r\n\r\n");
        read();
      } else if (i == 2) {
        frames_ = 0;
        next_ = Clock::now();
        tick();
      }
      accept(i);
    });
  }

  /** @brief Waits for the next question, and answers it. */
  void read()
  {
    asio::async_read_until(
      sockets_[0], asio::dynamic_buffer(text_), "\r\n\r\n",
      [this](std::error_code code, std::size_t size) {
        if (code) {
          is_running_ = false;
          return;
        }
        const std::string question = text_.substr(0, size - 4);
        text_.erase(0, size);
        const std::string said = answerTo(question);
        if (!said.empty()) {
          write(0, said + "\r\n\r\n");
        }
        read();
      });
  }

  /** @brief Finds an answer. */
  std::string answerTo(const std::string & question)
  {
    const std::lock_guard lock(mutex_);
    asked_.push_back(question);
    const auto found = answers_.find(question);
    const std::string said = found == answers_.end() ? "INVALID COMMAND" : found->second;
    const std::size_t mode = question.find("SETMODE ");
    if (mode != std::string::npos && !isRefusal(said)) {
      answers_[question.substr(0, mode) + "MODE?"] = "MODE " + question.substr(mode + 8);
    }
    if (question == "START" && !isRefusal(said) && said != "ARMED") {
      is_running_ = true;
    } else if (question == "STOP" || question == "QUIT") {
      is_running_ = false;
    }
    return said;
  }

  /** @brief Sends one radio frame, and waits for the next. */
  void tick()
  {
    if (is_running_) {
      write(1, frame(Port::EMG, 17));
      write(2, frame(Port::AUX, 2));
      ++frames_;
    }
    next_ += std::chrono::microseconds(13500);
    timer_.expires_at(next_);
    timer_.async_wait([this](std::error_code code) {
      if (!code) {
        tick();
      }
    });
  }

  /** @brief Writes the numbers of one radio frame as the base does. */
  std::string frame(Port port, std::size_t rows)
  {
    const std::lock_guard lock(mutex_);
    std::string bytes;
    for (std::size_t row = 0; row < rows; ++row) {
      for (std::size_t column = 0; column < kColumns[static_cast<std::size_t>(port)]; ++column) {
        const auto number = static_cast<float>(value_(port, row, column));
        std::array<char, sizeof(number)> four{};
        std::memcpy(four.data(), &number, four.size()); /* this computer is little endian too */
        bytes.append(four.data(), four.size());
      }
    }
    return bytes;
  }

  /** @brief Sends something. */
  void write(std::size_t i, const std::string & bytes)
  {
    std::error_code ignored;
    asio::write(sockets_[i], asio::buffer(bytes), ignored);
  }

  asio::io_context io_;
  std::array<asio::ip::tcp::acceptor, 3> acceptors_{
    asio::ip::tcp::acceptor{io_, {asio::ip::make_address("127.0.0.1"), 0}},
    asio::ip::tcp::acceptor{io_, {asio::ip::make_address("127.0.0.1"), 0}},
    asio::ip::tcp::acceptor{io_, {asio::ip::make_address("127.0.0.1"), 0}}};
  std::array<asio::ip::tcp::socket, 3> sockets_{
    asio::ip::tcp::socket{io_}, asio::ip::tcp::socket{io_}, asio::ip::tcp::socket{io_}};
  asio::steady_timer timer_{io_};
  Clock::time_point next_;
  std::string text_;
  std::uint64_t frames_{0};
  std::atomic<bool> is_running_{false};
  mutable std::mutex mutex_; /**< protects the rest */
  std::map<std::string, std::string> answers_{
    {"MASTER?", "YES"},
    {"STOP", "CANNOT COMPLETE"},
    {"QUIT", "BYE"},
    {"START", "OK"},
    {"BACKWARDS COMPATIBILITY OFF", "OK"},
    {"BACKWARDS COMPATIBILITY ON", "OK"},
    {"UPSAMPLE ON", "OK"},
    {"ENDIAN LITTLE", "OK"},
    {"VERSION?", "3.6.0"},
    {"BASE SERIAL?", "BID: 0222\n"},
    {"BASE FIRMWARE?", "Firmware: MA2902\n"},
    {"TRIGGER?", "START OFF STOP OFF"},
    {"TRIGGER START ON", "OK"},
    {"TRIGGER START OFF", "OK"},
    {"TRIGGER STOP ON", "OK"},
    {"FRAME INTERVAL?", "0.0135"},
    {"MAX SAMPLES EMG?", "17"},
    {"MAX SAMPLES AUX?", "2"},
  };
  std::vector<std::string> asked_;
  Value value_{flat};
  std::thread thread_;
};

}  // namespace delsys_trignosdk_client::test
