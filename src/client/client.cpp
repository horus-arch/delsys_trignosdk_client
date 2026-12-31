/**
 * @file client.cpp
 * @brief The calls, the thread, the callbacks and the report.
 */

#include "delsys_trignosdk_client/client.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <mutex>
#include <optional>
#include <thread>
#include <tuple>
#include <utility>

#include "client/critical.hpp"
#include "connection/base.hpp"
#include "connection/command_port.hpp"
#include "connection/data_port.hpp"
#include "sensors/sensor.hpp"
#include "timing/base_clock.hpp"

namespace delsys_trignosdk_client
{
namespace
{

using std::chrono::milliseconds;
using Seconds = std::chrono::duration<double>; /**< a time as a number */

constexpr milliseconds kLongestWait{100}; /**< longest wait for data: the thread looks around */
constexpr milliseconds kFirstData{5000};  /**< from START on, all sensors send within this time */
constexpr double kEnough = 0.5;           /**< part of the values that a calibration needs */

/** @brief What can be wrong with a sensor, and how a sentence about it begins. */
constexpr std::pair<ErrorCode, const char *> kProblems[]{
  {ErrorCode::SILENT, "No data from: "},
  {ErrorCode::NO_SIGNAL, "No values from: "},
  {ErrorCode::CALIBRATION_LOST, "Not calibrated any more, because the data stopped: "},
  {ErrorCode::NOT_CALIBRATED, "Not calibrated: "},
};

/**
 * @brief Writes a list for a person.
 * @param list The list until now, or nothing.
 * @param next What comes next in it.
 */
void append(std::string & list, const std::string & next)
{
  list += list.empty() ? "" : ", ";
  list += next;
}

/** @brief The error of a call without a connection. */
Error notConnected()
{
  return {ErrorCode::NOT_CONNECTED, "There is no connection to the base."};
}

/** @brief The error of a call inside a callback. */
Error wrongThread()
{
  return {ErrorCode::WRONG_THREAD, "This is not possible inside a callback."};
}

/** @brief The error of a call that disconnect() has ended. */
Error cancelled()
{
  return {ErrorCode::CANCELLED, "disconnect() was called."};
}

/**
 * @brief Finds the time of one of the values in a radio frame.
 * @param span The time of the radio frame.
 * @param row Which value, from 0 on.
 * @param rows How many there are. They have the same distance, and the last one ends the frame.
 * @return Its time.
 */
Clock::time_point timeOf(const Span & span, std::size_t row, std::size_t rows)
{
  const auto after = static_cast<Clock::rep>(rows - 1 - row);
  return span.end - (span.end - span.begin) * after / static_cast<Clock::rep>(rows);
}

}  // namespace

/** @brief All of the client. */
class Client::Impl
{
public:
  /** @brief Who hears what. */
  struct Callbacks
  {
    EmgCallback on_emg;           /**< see Client::onEmg() */
    InertialCallback on_inertial; /**< see Client::onInertial() */
    OtherCallback on_other;       /**< see Client::onOther() */
    ErrorCallback on_error;       /**< see Client::onError() */
    WarningCallback on_warning;   /**< see Client::onWarning() */
  };

  Impl() = default;
  ~Impl() { disconnect(); }
  Impl(const Impl &) = delete;
  Impl & operator=(const Impl &) = delete;
  Impl(Impl &&) = delete;
  Impl & operator=(Impl &&) = delete;

  /**
   * @brief Changes a callback.
   * @param member Which one.
   * @param callback The new callback.
   */
  template <typename Callback>
  void setCallback(Callback Callbacks::*member, Callback callback)
  {
    const std::lock_guard lock(mutex_);
    callbacks_.*member = std::move(callback);
  }

  /* For the next functions see Client. */

  Error connect(const Settings & settings);
  Error disconnect();
  bool isConnected() const;
  Error setStreaming(bool is_on);
  template <typename Data>
  bool getLatest(Data & data) const;
  Error calibrate();
  std::vector<Calibration> calibration() const;
  Report report();
  BaseInfo info() const;

  /**
   * @brief Connects only for a few questions: for scan(), pairSensor() and ask().
   * @param settings The settings.
   * @param needs_control True: without the control of the base it is an error.
   * @param function What to do with the base. It returns an error, or nothing.
   * @return An error, or nothing.
   */
  template <typename Function>
  Error visit(const Settings & settings, bool needs_control, Function function);

private:
  /** @brief What the thread tells the callbacks. */
  struct Output
  {
    std::vector<Emg> emg;                /**< for onEmg() */
    std::vector<InertialFrame> inertial; /**< for onInertial() */
    std::vector<Others> others;          /**< for onOther() */
    std::vector<std::string> warnings;   /**< for onWarning() */
    Error error;                         /**< for onError() */
  };

  /* -- Parts of connect() and disconnect(), in the thread of the caller -- */

  /**
   * @brief Forgets everything of the last connection.
   * @param settings The new settings.
   */
  void begin(const Settings & settings);

  /** @brief Ends the thread and all connections, if there is something to end. */
  void end();

  /**
   * @brief Sets the base up and starts the data.
   * @return An error, or nothing.
   */
  Error startBase();

  /**
   * @brief Waits until each sensor has sent something.
   * @return An error, or nothing.
   */
  Error waitForData();

  /* -- The thread -- */

  /** @brief The thread: from the network to the callbacks. */
  void run();

  /**
   * @brief Looks at all that is new.
   * @param now The time.
   * @return What the callbacks must hear.
   */
  Output process(Clock::time_point now);

  /**
   * @brief Takes the EMG of one radio frame.
   * @param table The numbers of the EMG port.
   * @param output Gets the data.
   */
  void takeEmg(const Table & table, Output & output);

  /**
   * @brief Takes all the rest of one radio frame.
   * @param table The numbers of the AUX port.
   * @param output Gets the data.
   */
  void takeAux(const Table & table, Output & output);

  /**
   * @brief Takes what is no raw EMG and no inertial data.
   * @param port The port that has sent it.
   * @param table The numbers of this port.
   * @param span The time of the radio frame.
   * @param output Gets the data, when a sensor has some.
   */
  void takeOthers(Port port, const Table & table, const Span & span, Output & output);

  /**
   * @brief Finds out if the connection or the data has ended.
   * @return LINK_LOST or STOPPED, or nothing.
   */
  Error findEnd();

  /**
   * @brief Calls a callback. When it throws, that is only counted.
   * @param callback The callback; can be empty.
   * @param argument What it gets.
   */
  template <typename Argument>
  void call(const std::function<void(const Argument &)> & callback, const Argument & argument);

  /** @brief True in the thread of the callbacks. */
  bool isOwnThread() const { return std::this_thread::get_id() == thread_id_.load(); }

  /** @brief True when disconnect() waits for the end of another call. */
  bool isCancelled() const
  {
    const std::lock_guard lock(mutex_);
    return cancels_ > 0;
  }

  /* -- With mutex_ held -- */

  /**
   * @brief Lists the sensors with a problem.
   * @param code The problem.
   * @param only_critical Only those that are critical, see Settings.
   * @return Their names, or nothing.
   */
  std::string sensorsWith(ErrorCode code, bool only_critical) const;

  /**
   * @brief Says if any sensor sends data.
   * @return True when one does.
   */
  bool isAnyHere() const;

  /**
   * @brief Finds out if something critical does not work.
   * @param now The time.
   * @return What it is, or nothing.
   */
  Error findTrouble(Clock::time_point now) const;

  /**
   * @brief Looks again at each sensor, and at what is wrong.
   * @param now The time.
   * @return The error, when it is a new one.
   */
  Error updateTrouble(Clock::time_point now);

  std::mutex command_mutex_; /**< one connect(), disconnect() or visit() at a time */

  std::thread thread_;                     /**< the thread */
  std::atomic<std::thread::id> thread_id_; /**< its number while it runs */
  std::atomic<bool> is_ending_{false};     /**< it must end */

  /* For the thread while it runs, otherwise for the one that holds command_mutex_ */
  Network network_;                                                 /**< for the three ports */
  CommandPort command_{network_, [this] { return isCancelled(); }}; /**< questions */
  DataPort emg_port_{network_, kColumns[0]};                        /**< the EMG */
  DataPort aux_port_{network_, kColumns[1]};                        /**< all the rest */
  Callbacks active_;                           /**< the callbacks as they were at connect() */
  BaseClock clock_{1.0, TimeSource::ESTIMATE}; /**< gives each radio frame its time */
  Layout layout_;                              /**< where the values are */

  std::mutex streaming_mutex_; /**< held while data is made and goes out: see stopStreaming() */
  bool is_streaming_{false};   /**< it is on */

  /* For all threads. No callback runs while this mutex is held. */
  mutable std::mutex mutex_;        /**< protects everything below */
  std::condition_variable changed_; /**< new data, the end, or disconnect() */
  Callbacks callbacks_;             /**< who hears what, from the next connect() on */
  Settings settings_;               /**< they change only without the thread */
  int cancels_{0};                  /**< calls of disconnect() that wait */
  bool is_connected_{false};        /**< see isConnected() */
  std::vector<Sensor> sensors_;     /**< one for each of the settings */
  bool is_calibrating_{false};      /**< calibrate() runs */
  Error trouble_;                   /**< what is wrong now, or how the connection has ended */
  std::optional<Clock::time_point> first_data_; /**< when the data began */
  std::vector<std::string> warnings_;           /**< for the next round of the thread */
  std::tuple<std::optional<Emg>, std::optional<InertialFrame>, std::optional<Others>>
    latest_;           /**< the last of each kind */
  Report report_;      /**< the numbers since connect() */
  Report last_report_; /**< the same at the last report() */
  BaseInfo info_;      /**< see info() */
};

/* -- Connection -------------------------------------------------------------------------------- */

Error Client::Impl::connect(const Settings & settings)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  if (settings.sensors.empty()) {
    return {ErrorCode::BAD_SETTINGS, "sensors: there must be one or more."};
  }
  const std::lock_guard command(command_mutex_);
  if (Error error = check(settings); error) {
    return error;
  }
  if (isConnected()) {
    return {ErrorCode::ALREADY_CONNECTED, "There is a connection already: disconnect first."};
  }
  end();
  begin(settings);

  Error error = startBase();
  if (!error) {
    thread_ = std::thread([this] { run(); });
    error = waitForData();
  }
  if (error) {
    end();
    const std::lock_guard lock(mutex_);
    for (const std::string & warning : warnings_) { /* nobody else would hear them */
      error.message += " " + warning;
    }
  }
  return error;
}

Error Client::Impl::disconnect()
{
  if (isOwnThread()) {
    return wrongThread();
  }
  {
    const std::lock_guard lock(mutex_);
    ++cancels_;
  }
  changed_.notify_all();
  const std::lock_guard command(command_mutex_); /* waits for the call that it has ended */
  end();
  const std::lock_guard lock(mutex_);
  --cancels_;
  return {};
}

bool Client::Impl::isConnected() const
{
  const std::lock_guard lock(mutex_);
  return is_connected_;
}

void Client::Impl::begin(const Settings & settings)
{
  const std::lock_guard lock(mutex_);
  active_ = callbacks_;
  settings_ = settings;
  sensors_.clear();
  first_data_.reset();
  trouble_ = {};
  warnings_.clear();
  latest_ = {};
  info_ = {};
  report_ = {};
  for (const SensorSettings & sensor : settings.sensors) {
    SensorReport & report = report_.sensors.emplace_back();
    report.name = sensor.name;
    report.number = sensor.number;
  }
}

void Client::Impl::end()
{
  {
    const std::lock_guard lock(mutex_);
    is_connected_ = false;
    trouble_ = {};
  }
  if (thread_.joinable()) {
    is_ending_ = true;
    thread_.join();
    is_ending_ = false;
  }
  command_.close(); /* first: the base stops the data before its ports are gone */
  emg_port_.connection().close();
  aux_port_.connection().close();
  const std::lock_guard lock(streaming_mutex_);
  is_streaming_ = false;
}

Error Client::Impl::startBase()
{
  if (Error error = command_.open(settings_, true); error) {
    return error;
  }
  Base base(command_, settings_);
  Error error = base.setUp();
  layout_ = base.layout();
  {
    const std::lock_guard lock(mutex_);
    info_ = base.info();
    warnings_ = base.warnings();
    if (!error) {
      clock_ = BaseClock(layout_.frame_interval, settings_.time_source);
      for (std::size_t i = 0; i < layout_.sensors.size(); ++i) {
        sensors_.emplace_back(settings_, i, layout_.sensors[i], layout_.rate(Port::AUX));
      }
    }
  }
  const std::pair<DataPort *, int> ports[] = {
    {&emg_port_, settings_.emg_port}, {&aux_port_, settings_.aux_port}};
  for (std::size_t i = 0; i < kPorts && !error; ++i) {
    const auto & [port, number] = ports[i];
    port->begin(layout_.rows[i]);
    error = port->connection().open(
      settings_.address, number, Clock::now() + settings_.connect_timeout,
      [this] { return isCancelled(); });
  }
  return error ? error : base.start();
}

Error Client::Impl::waitForData()
{
  std::unique_lock lock(mutex_);
  const auto is_complete = [this] {
    for (std::size_t i = 0; i < sensors_.size(); ++i) {
      if (info_.sensors[i].is_on && !report_.sensors[i].is_connected) {
        return false;
      }
    }
    return true;
  };
  if (!settings_.trigger.start) {
    changed_.wait_for(
      lock, kFirstData, [&] { return cancels_ > 0 || trouble_ || (first_data_ && is_complete()); });
  }
  if (cancels_ > 0) {
    return cancelled();
  }
  if (trouble_) {
    return trouble_;
  }
  if (!settings_.trigger.start) {
    if (!first_data_) {
      return {
        ErrorCode::NOTHING_ARRIVES,
        "The base has started, but no data arrives. Does its Trigno Control Utility show data?"};
    }
    if (const std::string silent = sensorsWith(ErrorCode::SILENT, isAnyHere()); !silent.empty()) {
      return {ErrorCode::SENSORS_MISSING, "The base has no data from: " + silent + "."};
    }
  }
  is_connected_ = true;
  last_report_ = report_;
  return {};
}

/* -- The thread -------------------------------------------------------------------------------- */

void Client::Impl::run()
{
  thread_id_ = std::this_thread::get_id();
  bool is_over = false;
  while (!is_ending_ && !is_over) {
    network_.wait(Clock::now() + kLongestWait, [this] {
      return is_ending_ || command_.hasNews() || emg_port_.hasNews() || aux_port_.hasNews();
    });
    Output output;
    {
      const std::lock_guard lock(streaming_mutex_); /* also for process(): see stopStreaming() */
      output = process(Clock::now());
      for (const std::string & warning : output.warnings) {
        call(active_.on_warning, warning);
      }
      if (is_streaming_) {
        for (const Emg & emg : output.emg) {
          call(active_.on_emg, emg);
        }
        for (const InertialFrame & inertial : output.inertial) {
          call(active_.on_inertial, inertial);
        }
        for (const Others & others : output.others) {
          call(active_.on_other, others);
        }
      }
    }
    if (const Error end = findEnd(); end) {
      const std::lock_guard lock(mutex_);
      trouble_ = end;
      output.error = is_connected_ ? end : Error{}; /* otherwise connect() returns it */
      is_connected_ = false;
      is_over = true;
      changed_.notify_all();
    }
    if (output.error) {
      call(active_.on_error, output.error);
    }
  }
  thread_id_ = std::thread::id();
}

Client::Impl::Output Client::Impl::process(Clock::time_point now)
{
  Output output;
  const std::lock_guard lock(mutex_);
  output.warnings = std::exchange(warnings_, {});
  while (const std::optional<Table> table = emg_port_.next()) {
    takeEmg(*table, output);
  }
  while (const std::optional<Table> table = aux_port_.next()) {
    takeAux(*table, output);
  }
  output.error = updateTrouble(now);
  changed_.notify_all();
  return output;
}

void Client::Impl::takeEmg(const Table & table, Output & output)
{
  const Span span = clock_.spanOf(table.counter, table.arrival);
  first_data_ = first_data_.value_or(table.arrival);
  Emg emg;
  emg.time = timeOf(span, 0, table.rows);
  emg.rate = layout_.rate(Port::EMG);
  for (Sensor & sensor : sensors_) {
    sensor.take(Port::EMG, table);
    sensor.addEmg(table, emg);
  }
  if (!emg.channels.empty()) {
    std::get<std::optional<Emg>>(latest_) = emg;
    output.emg.push_back(std::move(emg));
  }
  takeOthers(Port::EMG, table, span, output);
}

void Client::Impl::takeAux(const Table & table, Output & output)
{
  const Span span = clock_.spanOf(table.counter, table.arrival);
  first_data_ = first_data_.value_or(table.arrival);
  for (Sensor & sensor : sensors_) {
    sensor.take(Port::AUX, table);
  }
  for (std::size_t row = 0; row < table.rows; ++row) {
    InertialFrame inertial;
    inertial.time = timeOf(span, row, table.rows);
    for (Sensor & sensor : sensors_) {
      sensor.addInertial(table, row, inertial);
    }
    if (!inertial.sensors.empty()) {
      std::get<std::optional<InertialFrame>>(latest_) = inertial;
      output.inertial.push_back(std::move(inertial));
    }
  }
  takeOthers(Port::AUX, table, span, output);
}

void Client::Impl::takeOthers(Port port, const Table & table, const Span & span, Output & output)
{
  Others others;
  others.time = timeOf(span, 0, table.rows);
  others.rate = layout_.rate(port);
  for (const Sensor & sensor : sensors_) {
    sensor.addOthers(port, table, others);
  }
  if (!others.channels.empty()) {
    std::get<std::optional<Others>>(latest_) = others;
    output.others.push_back(std::move(others));
  }
}

Error Client::Impl::findEnd()
{
  Error error = command_.lost();
  if (!error && command_.hasStopped()) {
    return {
      ErrorCode::STOPPED,
      "The data has ended, by the stop trigger or by another program. Connect again."};
  }
  for (DataPort * const port : {&emg_port_, &aux_port_}) {
    if (!error && !port->connection().isOpen()) {
      error = {
        ErrorCode::LINK_LOST,
        "The base has closed a data port (" + port->connection().reason() + "). Connect again."};
    }
  }
  return error;
}

template <typename Argument>
void Client::Impl::call(
  const std::function<void(const Argument &)> & callback, const Argument & argument)
{
  if (!callback) {
    return;
  }
  std::string reason;
  try {
    callback(argument);
    return;
  } catch (const std::exception & error) {
    reason = error.what();
  } catch (...) {
    reason = "not a std::exception";
  }
  const std::lock_guard lock(mutex_);
  ++report_.callback_errors;
  report_.callback_error = reason;
}

/* -- With the mutex held ----------------------------------------------------------------------- */

std::string Client::Impl::sensorsWith(ErrorCode code, bool only_critical) const
{
  std::string names;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    const std::string & name = settings_.sensors[i].name;
    const ErrorCode problem =
      report_.sensors[i].is_connected ? sensors_[i].chips().problem().code : ErrorCode::SILENT;
    if (problem == code && (!only_critical || isCritical(settings_.critical, name))) {
      append(names, name);
    }
  }
  return names;
}

bool Client::Impl::isAnyHere() const
{
  return std::any_of(
    report_.sensors.begin(), report_.sensors.end(),
    [](const SensorReport & sensor) { return sensor.is_connected; });
}

Error Client::Impl::findTrouble(Clock::time_point now) const
{
  if (!first_data_) {
    return {};
  }
  /* After a start trigger a sensor can be a little later than the others. */
  const bool is_starting = now - *first_data_ < settings_.lost_timeout;
  if (!is_starting && !isAnyHere()) {
    return {
      ErrorCode::SILENT,
      "No sensor sends anything any more. Are they on, and is the base plugged in?"};
  }
  for (const auto & [code, sentence] : kProblems) {
    const std::string names = sensorsWith(code, true);
    const bool is_error =
      code != ErrorCode::NOT_CALIBRATED && (code != ErrorCode::SILENT || !is_starting);
    if (is_error && !names.empty()) {
      return {code, sentence + names + "."};
    }
  }
  return {};
}

Error Client::Impl::updateTrouble(Clock::time_point now)
{
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    SensorReport & report = report_.sensors[i];
    report.received = sensors_[i].received();
    report.is_connected =
      report.received > 0 && now - sensors_[i].lastSeen() < settings_.lost_timeout;
    if (now - sensors_[i].lastSeen() > kLongestGap + Seconds(layout_.frame_interval)) {
      sensors_[i].chips().interrupt();
    }
  }
  if (!is_connected_) {
    return {}; /* connect() looks at it */
  }
  const ErrorCode before = trouble_.code;
  trouble_ = findTrouble(now);
  return trouble_.code != before ? trouble_ : Error{};
}

/* -- Data, calibration and state --------------------------------------------------------------- */

Error Client::Impl::setStreaming(bool is_on)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard lock(streaming_mutex_);
  if (!isConnected()) {
    return notConnected();
  }
  is_streaming_ = is_on;
  return {};
}

template <typename Data>
bool Client::Impl::getLatest(Data & data) const
{
  const std::lock_guard lock(mutex_);
  const auto & latest = std::get<std::optional<Data>>(latest_);
  if (!is_connected_ || !latest) {
    return false;
  }
  data = *latest;
  return true;
}

Error Client::Impl::calibrate()
{
  if (isOwnThread()) {
    return wrongThread();
  }
  std::unique_lock lock(mutex_);
  if (!is_connected_) {
    return notConnected();
  }
  if (is_calibrating_) {
    return {ErrorCode::CALIBRATING, "A calibration runs already."};
  }
  if (std::none_of(sensors_.begin(), sensors_.end(), [](const Sensor & sensor) {
        return sensor.hasGyroscope();
      })) {
    return {ErrorCode::NO_GYROSCOPE, "Not calibrated: no sensor has a gyroscope in its mode."};
  }
  is_calibrating_ = true;
  for (Sensor & sensor : sensors_) {
    sensor.chips().beginCalibration();
  }
  changed_.wait_for(
    lock, settings_.calibration_duration, [this] { return cancels_ > 0 || !is_connected_; });
  is_calibrating_ = false;
  if (cancels_ > 0 || !is_connected_) {
    return !is_connected_ && trouble_ ? trouble_ : cancelled();
  }

  Error error;
  std::string silent;
  std::size_t good = 0;
  const double least =
    kEnough * Seconds(settings_.calibration_duration).count() * info_.inertial_rate;
  for (std::size_t i = 0; i < sensors_.size(); ++i) {
    if (!sensors_[i].hasGyroscope()) {
      continue;
    }
    const std::string & name = settings_.sensors[i].name;
    const Error problem = sensors_[i].chips().finishCalibration(static_cast<std::size_t>(least));
    if (!problem) {
      ++good;
    } else if (!report_.sensors[i].is_connected && !isCritical(settings_.critical, name)) {
      append(silent, name);
    } else {
      error.code = error ? error.code : problem.code;
      error.message += (error.message.empty() ? "" : " ") + problem.message;
    }
  }
  if (!error && good == 0) {
    return {ErrorCode::TOO_FEW_SAMPLES, "Not calibrated: no sensor sends anything."};
  }
  if (!silent.empty()) {
    warnings_.push_back("The calibration is without: " + silent + ".");
  }
  error.message += error && good > 0 ? " The others are calibrated now." : "";
  return error;
}

std::vector<Calibration> Client::Impl::calibration() const
{
  const std::lock_guard lock(mutex_);
  std::vector<Calibration> result;
  std::transform(
    sensors_.begin(), sensors_.end(), std::back_inserter(result),
    [](const Sensor & sensor) { return sensor.chips().calibration(); });
  return result;
}

Report Client::Impl::report()
{
  const std::lock_guard lock(mutex_);
  Report report = report_;
  if (!is_connected_) {
    for (SensorReport & sensor : report.sensors) {
      sensor.is_connected = false;
    }
    report.message = trouble_ ? trouble_.message : notConnected().message;
    return report;
  }
  const Clock::time_point now = Clock::now();
  for (std::size_t i = 0; i < report.sensors.size(); ++i) {
    SensorReport & sensor = report.sensors[i];
    sensor.rate = sensors_[i].rate(now);
    sensor.age = sensor.received > 0 ? Seconds(now - sensors_[i].lastSeen()).count() : kNaN;
    if (sensor.is_connected) {
      report.rate = std::fmin(report.rate, sensor.rate); /* NaN does not count */
    }
  }
  const Report before = std::exchange(last_report_, report_);
  if (trouble_) {
    report.message = trouble_.message;
    return report;
  }
  if (!first_data_) {
    report.health = Health::GOOD;
    report.waits_for_trigger = true;
    report.message = "Waits for the start trigger.";
    return report;
  }

  for (const auto & [code, sentence] : kProblems) {
    if (const std::string names = sensorsWith(code, false); !names.empty()) {
      report.warning += (report.warning.empty() ? "" : " ") + std::string(sentence) + names + ".";
    }
  }
  if (report.callback_errors > before.callback_errors) {
    report.warning += std::string(report.warning.empty() ? "" : " ") +
                      "A callback failed: " + report.callback_error + ".";
  }
  report.health = report.warning.empty() ? Health::GOOD : Health::WARNING;
  report.message = std::isnan(report.rate)
                     ? "The data comes."
                     : std::to_string(std::lround(report.rate)) + " radio frames per second.";
  report.message += (report.warning.empty() ? "" : " ") + report.warning;
  return report;
}

BaseInfo Client::Impl::info() const
{
  const std::lock_guard lock(mutex_);
  return info_;
}

/* -- Without a connection ---------------------------------------------------------------------- */

template <typename Function>
Error Client::Impl::visit(const Settings & settings, bool needs_control, Function function)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard command(command_mutex_);
  if (Error error = check(settings); error) {
    return error;
  }
  if (isConnected()) {
    return {ErrorCode::ALREADY_CONNECTED, "This client is connected: disconnect first."};
  }
  end(); /* what is left after LINK_LOST */
  Error error = command_.open(settings, needs_control);
  if (!error) {
    error = function(command_);
  }
  command_.close();
  return error;
}

/* -- Client: every call goes to its Impl ------------------------------------------------------- */

Client::Client() : impl_(std::make_unique<Impl>())
{
}

Client::~Client() = default;

void Client::onEmg(EmgCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_emg, std::move(callback));
}

void Client::onInertial(InertialCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_inertial, std::move(callback));
}

void Client::onOther(OtherCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_other, std::move(callback));
}

void Client::onError(ErrorCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_error, std::move(callback));
}

void Client::onWarning(WarningCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_warning, std::move(callback));
}

Error Client::connect(const Settings & settings)
{
  return impl_->connect(settings);
}

Error Client::disconnect()
{
  return impl_->disconnect();
}

bool Client::isConnected() const
{
  return impl_->isConnected();
}

Error Client::startStreaming()
{
  return impl_->setStreaming(true);
}

Error Client::stopStreaming()
{
  return impl_->setStreaming(false);
}

/** @cond the pages show the declaration in client.hpp */
template <typename Data>
bool Client::getLatest(Data & data) const
{
  return impl_->getLatest(data);
}

template bool Client::getLatest(Emg & data) const;
template bool Client::getLatest(InertialFrame & data) const;
template bool Client::getLatest(Others & data) const;
/** @endcond */

Error Client::calibrate()
{
  return impl_->calibrate();
}

std::vector<Calibration> Client::calibration() const
{
  return impl_->calibration();
}

Report Client::report()
{
  return impl_->report();
}

BaseInfo Client::info() const
{
  return impl_->info();
}

Error Client::scan(const Settings & settings, BaseInfo & found)
{
  return impl_->visit(settings, false, [&](CommandPort & port) {
    Settings only_the_base = settings;
    only_the_base.sensors.clear();
    Base base(port, only_the_base);
    Error error = base.scan();
    found = base.info();
    return error;
  });
}

Error Client::pairSensor(
  const Settings & settings, int number, std::chrono::milliseconds duration, bool replace)
{
  if (number < 1 || number > kPlaces) {
    return {ErrorCode::BAD_SETTINGS, "The place of a sensor must be 1 to 16."};
  }
  return impl_->visit(settings, true, [&](CommandPort & port) {
    return Base(port, settings).pair(number, duration, replace);
  });
}

Error Client::ask(const Settings & settings, const std::string & text, std::string & answer)
{
  return impl_->visit(settings, false, [&](CommandPort & port) { return port.ask(text, answer); });
}

}  // namespace delsys_trignosdk_client
