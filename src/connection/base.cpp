/**
 * @file base.cpp
 * @brief The Trigno base: which sensors it has, how they are set up, and where their values are.
 */

#include "connection/base.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "client/critical.hpp"

namespace delsys_trignosdk_client
{
namespace
{

constexpr double kLowRange = 0.0055;     /**< of the EMG [V] */
constexpr double kHighRange = 0.011;     /**< the same [V] */
constexpr double kLowestEmgRate = 500.0; /**< raw EMG has 963 Hz or more, the RMS 222 Hz at most */
constexpr double kSameRate = 0.01;       /**< a smaller part of difference does not count */
constexpr int kMostRows = 1000;          /**< in one radio frame; more is no answer */
constexpr double kLongestInterval = 1.0; /**< between two radio frames; it is 0.0135 s [s] */
constexpr int kFixedEmgRows = 15;        /**< with backwards compatibility: 1111 Hz */
constexpr int kUpsampledEmgRows = 27;    /**< the same with upsampling: 2000 Hz */
constexpr int kFixedAuxRows = 2;         /**< with backwards compatibility: 148 Hz */

/**
 * @brief Names a sensor for a person.
 * @param sensor Its settings.
 * @return As "right_shank (sensor 2)".
 */
std::string nameOf(const SensorSettings & sensor)
{
  return sensor.name + " (sensor " + std::to_string(sensor.number) + ")";
}

/**
 * @brief Writes a rate for a person.
 * @param rate The rate [Hz].
 * @return The text.
 */
std::string hertz(double rate)
{
  return std::to_string(std::lround(rate)) + " Hz";
}

/**
 * @brief Finds out what a channel measures.
 * @param unit The answer to `UNITS?`.
 * @param otherwise What it is when the unit does not say it.
 * @return The kind.
 */
ChannelKind kindOf(const std::string & unit, ChannelKind otherwise)
{
  switch (unitOf(unit).value_or(Unit{}).quantity) {
    case Quantity::ACCELERATION:
      return ChannelKind::ACCELERATION;
    case Quantity::ANGULAR_VELOCITY:
      return ChannelKind::ANGULAR_VELOCITY;
    case Quantity::MAGNETIC_FIELD:
      return ChannelKind::MAGNETIC_FIELD;
    case Quantity::ORIENTATION:
      return ChannelKind::ORIENTATION;
    case Quantity::VOLTAGE:
      break;
  }
  return otherwise;
}

/**
 * @brief Finds the end of a pairing, as in `SENSOR 1 PAIR COMPLETE`.
 * @param line What the base says. When it begins to wait it says `... TO COMPLETE PAIR`.
 * @return True when a sensor was paired.
 */
bool isPaired(const std::string & line)
{
  return line.find("PAIR COMPLETE") != std::string::npos;
}

}  // namespace

Base::Base(CommandPort & port, const Settings & settings) : port_(port), settings_(settings)
{
  layout_.sensors.resize(settings.sensors.size());
  for (const SensorSettings & sensor : settings.sensors) {
    SensorInfo & info = info_.sensors.emplace_back();
    info.name = sensor.name;
    info.number = sensor.number;
  }
}

/* -- Questions --------------------------------------------------------------------------------- */

Error Base::askBase()
{
  Error error = port_.askOptional("VERSION?", info_.version);
  error = error ? error : port_.askOptional("BASE SERIAL?", info_.serial);
  return error ? error : port_.askOptional("BASE FIRMWARE?", info_.firmware);
}

Error Base::askRates()
{
  int emg_rows = 0;
  int aux_rows = 0;
  Error error = port_.askNumber("FRAME INTERVAL?", info_.frame_interval);
  error = error ? error : port_.askCount("MAX SAMPLES EMG?", 0, kMostRows, emg_rows);
  error = error ? error : port_.askCount("MAX SAMPLES AUX?", 0, kMostRows, aux_rows);
  if (error) {
    return error;
  }
  if (info_.frame_interval <= 0.0 || info_.frame_interval > kLongestInterval) {
    return {
      ErrorCode::WRONG_ANSWER, "The base says that its radio frames are " +
                                 std::to_string(info_.frame_interval) + " s apart."};
  }
  if (settings_.backwards_compatibility) {
    /* The base sends the fixed rates, but still answers with those of the sensors. */
    emg_rows = settings_.upsampling ? kUpsampledEmgRows : kFixedEmgRows;
    aux_rows = aux_rows > 0 ? kFixedAuxRows : 0;
  }
  layout_.frame_interval = info_.frame_interval;
  layout_.rows = {static_cast<std::size_t>(emg_rows), static_cast<std::size_t>(aux_rows)};
  info_.emg_rate = layout_.rate(Port::EMG);
  info_.inertial_rate = layout_.rate(Port::AUX);
  return {};
}

Error Base::askSensor(SensorInfo & info)
{
  const int number = info.number;
  Error error = port_.askYesOrNo(sensorCommand(number, "PAIRED?"), info.is_paired);
  if (error || !info.is_paired) {
    return error;
  }
  error = port_.askYesOrNo(sensorCommand(number, "ACTIVE?"), info.is_on);
  if (error || !info.is_on) {
    return error;
  }
  std::string type;
  error = port_.askOptional(sensorCommand(number, "TYPE?"), type);
  info.type = sensorType(type).number < 0 ? type : sensorType(type).name;
  types_[static_cast<std::size_t>(number)] = sensorType(type);
  error = error ? error : port_.askOptional(sensorCommand(number, "SERIAL?"), info.serial);
  return error ? error : port_.askOptional(sensorCommand(number, "FIRMWARE?"), info.firmware);
}

Error Base::askMode(SensorInfo & info)
{
  std::string range;
  std::string bandwidth;
  Error error = port_.askOptional(sensorCommand(info.number, "MODE?"), info.mode_text);
  error = error ? error : port_.askOptional(sensorCommand(info.number, "RANGE?"), range);
  error = error ? error : port_.askOptional(sensorCommand(info.number, "BANDWIDTH?"), bandwidth);
  info.mode = modeNumber(info.mode_text).value_or(-1);
  if (hasWord(range, "LOW")) {
    info.emg_range = kLowRange;
  } else if (hasWord(range, "HIGH")) {
    info.emg_range = kHighRange;
  }
  if (hasWord(bandwidth, "NARROW")) {
    info.high_pass = 20.0;
    info.low_pass = 450.0;
  } else if (hasWord(bandwidth, "WIDE")) {
    info.high_pass = 10.0;
    info.low_pass = 850.0;
  }
  return error;
}

Error Base::askChannels(SensorInfo & info, int & emg_count, bool with_all)
{
  int aux_count = 0;
  Error error = port_.askCount(
    sensorCommand(info.number, "EMGCHANNELCOUNT?"), 0, static_cast<int>(kColumns[0]), emg_count);
  error = error ? error
                : port_.askCount(
                    sensorCommand(info.number, "AUXCHANNELCOUNT?"), 0,
                    static_cast<int>(kColumns[1]), aux_count);
  const ChannelKind own_kind = types_[static_cast<std::size_t>(info.number)].kind;
  for (int channel = 1; channel <= emg_count + aux_count && !error; ++channel) {
    ChannelInfo & one = info.channels.emplace_back();
    const bool is_emg = channel <= emg_count;
    error = port_.askOptional(channelCommand(info.number, channel, "UNITS?"), one.unit);
    if (!error && (is_emg || with_all)) {
      error = askRate(info.number, channel, one.rate);
    }
    if (!error && with_all) {
      std::string gain;
      error = port_.askOptional(channelCommand(info.number, channel, "GAIN?"), gain);
      one.gain = number(gain).value_or(kNaN);
    }
    if (!is_emg) {
      one.kind = kindOf(one.unit, own_kind == ChannelKind::EMG ? ChannelKind::OTHER : own_kind);
    } else if (own_kind == ChannelKind::EMG && one.rate < kLowestEmgRate) {
      one.kind = ChannelKind::EMG_RMS;
    } else {
      one.kind = own_kind;
    }
  }
  return error;
}

Error Base::askRate(int number, int channel, double & rate)
{
  std::string answer;
  for (const std::string & word : {rate_word_, std::string("RATES?")}) {
    if (Error error = port_.askOptional(channelCommand(number, channel, word), answer); error) {
      return error;
    }
    if (const std::optional<double> value = delsys_trignosdk_client::number(answer)) {
      rate = *value;
      rate_word_ = word;
      return {};
    }
  }
  double samples = 0.0;
  Error error = port_.askNumber(channelCommand(number, channel, "SAMPLES?"), samples);
  rate = samples / info_.frame_interval;
  return error;
}

/* -- The set-up -------------------------------------------------------------------------------- */

Error Base::setUp()
{
  Error error = prepare();
  std::string missing;
  bool is_critical_missing = false;
  for (std::size_t i = 0; i < settings_.sensors.size() && !error; ++i) {
    SensorInfo & info = info_.sensors[i];
    error = askSensor(info);
    if (!info.is_on) {
      missing += (missing.empty() ? "" : ", ") + nameOf(settings_.sensors[i]) +
                 (info.is_paired ? " is off" : " is not paired");
      is_critical_missing |= isCritical(settings_.critical, settings_.sensors[i].name);
    }
  }
  if (error) {
    return error;
  }
  if (!missing.empty()) {
    const bool is_any_on = std::any_of(
      info_.sensors.begin(), info_.sensors.end(),
      [](const SensorInfo & info) { return info.is_on; });
    if (is_critical_missing || !is_any_on) {
      return {ErrorCode::SENSORS_MISSING, "Missing: " + missing + "."};
    }
    warnings_.push_back("Without: " + missing + ". They stay out until the next connection.");
  }

  for (std::size_t i = 0; i < settings_.sensors.size() && !error; ++i) {
    if (info_.sensors[i].is_on) {
      error = setMode(settings_.sensors[i]);
    }
  }
  /* Only now: the modes of all sensors decide the rates and the columns. */
  error = error ? error : askRates();
  error = error ? error : findFirstIndex();
  for (std::size_t i = 0; i < settings_.sensors.size() && !error; ++i) {
    if (info_.sensors[i].is_on) {
      error = locate(i);
    }
  }
  info_.answer_time = port_.answerTime();
  return error;
}

Error Base::prepare()
{
  std::string answer; /* a refusal means that no data was on */
  Error error = port_.askOptional("STOP", answer);
  error = error ? error
                : port_.command(
                    settings_.backwards_compatibility ? "BACKWARDS COMPATIBILITY ON"
                                                      : "BACKWARDS COMPATIBILITY OFF");
  if (!error && settings_.backwards_compatibility) {
    error = port_.command(settings_.upsampling ? "UPSAMPLE ON" : "UPSAMPLE OFF");
  }
  error = error ? error : port_.command("ENDIAN LITTLE");
  error = error ? error : askBase();
  return error ? error : setTriggers();
}

Error Base::setTriggers()
{
  /* The base keeps them: one that another program has left on would hold the data back. */
  std::string answer;
  if (Error error = port_.askOptional("TRIGGER?", answer); error) {
    return error;
  }
  const std::pair<std::string, bool> triggers[] = {
    {"START", settings_.trigger.start}, {"STOP", settings_.trigger.stop}};
  for (const auto & [which, is_wanted] : triggers) {
    if (triggerState(answer, which).value_or(false) == is_wanted) {
      continue;
    }
    const std::string text = "TRIGGER " + which + (is_wanted ? " ON" : " OFF");
    if (Error error = port_.command(text); error) {
      return error;
    }
  }
  return {};
}

Error Base::setMode(const SensorSettings & sensor)
{
  const std::string question = sensorCommand(sensor.number, "MODE?");
  std::string answer;
  if (Error error = port_.askOptional(question, answer); error) {
    return error;
  }
  if (sensor.mode >= 0 && modeNumber(answer) != sensor.mode) {
    const std::string mode = std::to_string(sensor.mode);
    const std::string advice = " With mode -1 it is used as it is.";
    Error error = port_.ask(sensorCommand(sensor.number, "SETMODE " + mode), answer);
    if (error) {
      return error;
    }
    if (isRefusal(answer)) {
      return {
        ErrorCode::WRONG_ANSWER, nameOf(sensor) + " does not take mode " + mode +
                                   ". Section 7 of the manual lists the modes of each type." +
                                   advice};
    }
    error = port_.askOptional(question, answer);
    if (error) {
      return error;
    }
    if (modeNumber(answer) != sensor.mode) {
      return {
        ErrorCode::WRONG_ANSWER, nameOf(sensor) + " was told to take mode " + mode +
                                   ", but it says \"" + answer + "\"." + advice};
    }
  }

  Error error;
  if (sensor.range != EmgRange::KEEP) {
    error = port_.command(sensorCommand(
      sensor.number, sensor.range == EmgRange::LOW ? "SETRANGE LOW" : "SETRANGE HIGH"));
  }
  if (!error && sensor.bandwidth != EmgBandwidth::KEEP) {
    error = port_.command(sensorCommand(
      sensor.number,
      sensor.bandwidth == EmgBandwidth::NARROW ? "SETBANDWIDTH NARROW" : "SETBANDWIDTH WIDE"));
  }
  return error;
}

Error Base::findFirstIndex()
{
  if (settings_.first_index >= 0) {
    first_index_ = settings_.first_index;
    return {};
  }
  /* The first sensor that is on has no other one before it that could move its columns. The base
     gives a sensor that is off an index without a meaning. */
  for (int place = 1; place <= kPlaces; ++place) {
    SensorInfo sensor;
    sensor.number = place;
    if (Error error = askSensor(sensor); error) {
      return error;
    }
    if (!sensor.is_on) {
      continue;
    }
    std::string answer;
    if (Error error = port_.askOptional(sensorCommand(place, "STARTINDEX?"), answer); error) {
      return error;
    }
    const std::optional<double> index = number(answer);
    if (index && (*index == place - 1 || *index == place)) {
      first_index_ = *index == place ? 1 : 0;
      return {};
    }
    return {
      ErrorCode::WRONG_ANSWER,
      "It is not clear if the base counts from 0 or from 1: it says \"" + answer +
        "\" for the STARTINDEX of its first sensor that is on, which is sensor " +
        std::to_string(place) + ". Set first_index."};
  }
  return {ErrorCode::SENSORS_MISSING, "No sensor of the base is on."};
}

Error Base::locate(std::size_t index)
{
  const SensorSettings & sensor = settings_.sensors[index];
  SensorInfo & info = info_.sensors[index];
  SensorLayout & layout = layout_.sensors[index];
  int start = 0;
  int emg_channels = 0;
  Error error = askMode(info);
  error = error ? error : askChannels(info, emg_channels, false);
  error = error ? error
                : port_.askCount(
                    sensorCommand(sensor.number, "STARTINDEX?"), first_index_,
                    first_index_ + kPlaces - 1, start);
  if (error) {
    return error;
  }

  const auto first = static_cast<std::size_t>(start - first_index_);
  const auto emg_count = static_cast<std::size_t>(emg_channels);
  const std::size_t aux_count = info.channels.size() - emg_count;
  const bool can_rest = types_[static_cast<std::size_t>(sensor.number)].can_rest;
  layout.is_on = true;
  layout.ports = {
    Columns{first, emg_count, !can_rest}, Columns{first * kAuxPerPlace, aux_count, !can_rest}};
  for (std::size_t port = 0; port < kPorts; ++port) {
    const Columns & columns = layout.ports[port];
    const bool has_no_rows = columns.count > 0 && layout_.rows[port] == 0;
    if (columns.first + columns.count > kColumns[port] || has_no_rows) {
      return {
        ErrorCode::WRONG_ANSWER, nameOf(sensor) + ": what the base says about its " +
                                   std::to_string(info.channels.size()) +
                                   " channels does not fit into the data."};
    }
  }
  for (std::size_t channel = 0; channel < emg_count; ++channel) {
    if (error = sortEmg(index, channel); error) {
      return error;
    }
  }
  sortAux(index);
  if (layout.isInertial()) {
    layout.ports[1].shows_loss = true; /* gravity is never 0, whatever the others show */
  }
  findWarnings(index);
  return {};
}

Error Base::sortEmg(std::size_t index, std::size_t channel)
{
  const ChannelInfo & info = info_.sensors[index].channels[channel];
  SensorLayout & layout = layout_.sensors[index];
  const std::optional<Unit> unit = unitOf(info.unit);
  const std::size_t column = layout.ports[0].first + channel;
  if (info.kind != ChannelKind::EMG) {
    layout.others[0].push_back({channel, info.kind, column, unit.value_or(Unit{}).scale});
    return {};
  }
  if (!unit || unit->quantity != Quantity::VOLTAGE) {
    return {
      ErrorCode::WRONG_ANSWER, nameOf(settings_.sensors[index]) +
                                 ": the base gives the unit of its EMG as \"" + info.unit +
                                 "\". This library does not know it."};
  }
  layout.emg_scales.push_back(unit->scale);
  return {};
}

void Base::sortAux(std::size_t index)
{
  const std::vector<ChannelInfo> & channels = info_.sensors[index].channels;
  SensorLayout & layout = layout_.sensors[index];
  const std::size_t first = layout.ports[0].count;
  std::size_t i = first;
  while (i < channels.size()) {
    const ChannelKind kind = channels[i].kind;
    const std::size_t column = layout.ports[1].first + i - first;
    const double scale = unitOf(channels[i].unit).value_or(Unit{}).scale;
    std::optional<Axes> * axes = nullptr;
    if (kind == ChannelKind::ACCELERATION) {
      axes = &layout.acceleration;
    } else if (kind == ChannelKind::ANGULAR_VELOCITY) {
      axes = &layout.angular_velocity;
    } else if (kind == ChannelKind::MAGNETIC_FIELD) {
      axes = &layout.magnetic_field;
    }
    std::size_t end = i;
    while (end < channels.size() && channels[end].kind == kind) {
      ++end;
    }
    if (axes != nullptr && !*axes && end - i >= 3) {
      *axes = Axes{column, scale};
      i += 3;
    } else if (
      kind == ChannelKind::ORIENTATION && settings_.filter == Filter::DEVICE && end - i == 4) {
      layout.orientation = column;
      i = end;
    } else {
      layout.others[1].push_back({i, kind, column, scale});
      ++i;
    }
  }
}

void Base::findWarnings(std::size_t index)
{
  const SensorInfo & info = info_.sensors[index];
  const SensorLayout & layout = layout_.sensors[index];
  const std::string name = nameOf(settings_.sensors[index]);
  const SensorType & type = types_[static_cast<std::size_t>(info.number)];
  if (type.number < 0) {
    warnings_.push_back(
      name + " is of the type \"" + info.type +
      "\", which is not in the manual. It counts as EMG.");
  }
  if (!layout.emg_scales.empty()) {
    const double rate = info.channels.front().rate;
    if (std::abs(rate / info_.emg_rate - 1.0) > kSameRate) {
      warnings_.push_back(
        name + " measures EMG with " + hertz(rate) + ", and the base makes " +
        hertz(info_.emg_rate) + " of it" +
        (settings_.backwards_compatibility
           ? "."
           : ", the rate of the fastest sensor. Give all sensors the same mode to avoid it."));
    }
  }
  for (const OtherColumn & other : layout.others[1]) {
    const std::string & unit = info.channels[other.channel].unit;
    if (type.kind == ChannelKind::EMG && !unit.empty() && !unitOf(unit)) {
      warnings_.push_back(name + ": this library does not know the unit \"");
      warnings_.back() += unit + "\" of its channel " + std::to_string(other.channel + 1);
      warnings_.back() += ". It comes with onOther(), as the base sends it.";
    }
  }
  const bool is_unused = std::any_of(
    layout.others[1].begin(), layout.others[1].end(),
    [](const OtherColumn & other) { return other.kind == ChannelKind::ORIENTATION; });
  const bool is_ours = settings_.filter == Filter::VQF || settings_.filter == Filter::COMPLEMENTARY;
  if (settings_.inertial && is_ours && is_unused) {
    warnings_.push_back(
      name +
      " calculates its orientation itself in this mode: this library cannot. Choose the filter "
      "\"device\".");
  }
  if (settings_.inertial && settings_.filter == Filter::DEVICE && !layout.orientation) {
    warnings_.push_back(name + " does not calculate its orientation itself in this mode.");
  }
  if (settings_.magnetometer && layout.angular_velocity && !layout.magnetic_field) {
    warnings_.push_back(name + " has no magnetometer in this mode: its heading can drift.");
  }
}

Error Base::start()
{
  static_cast<void>(port_.hasStopped()); /* that was for the data of somebody else */
  return port_.command("START");
}

/* -- The other calls --------------------------------------------------------------------------- */

Error Base::scan()
{
  info_.sensors.assign(kPlaces, {});
  Error error = askBase();
  error = error ? error : askRates();
  for (int place = 1; place <= kPlaces && !error; ++place) {
    SensorInfo & info = info_.sensors[static_cast<std::size_t>(place - 1)];
    info.number = place;
    error = askSensor(info);
    if (!error && info.is_on) {
      int ignored = 0;
      error = askMode(info);
      error = error ? error : askChannels(info, ignored, true);
    }
  }
  info_.answer_time = port_.answerTime();
  return error;
}

Error Base::pair(int number, std::chrono::milliseconds duration, bool replace)
{
  SensorInfo before;
  before.number = number;
  if (Error error = askSensor(before); error) {
    return error;
  }
  const std::string place = "place " + std::to_string(number);
  if (before.is_paired && !replace) {
    return {ErrorCode::PLACE_TAKEN, "There is a sensor at " + place + " already."};
  }
  std::string line;
  if (Error error = port_.ask(sensorCommand(number, "PAIR"), line); error) {
    return error;
  }
  if (isRefusal(line)) {
    return {
      ErrorCode::WRONG_ANSWER, "The base does not begin to pair at " + place + ". It says: " +
                                 line + ". While the data is on it is not possible."};
  }
  const Clock::time_point until = Clock::now() + duration;
  while (!isPaired(line)) {
    Error error = port_.readLine(until, line);
    if (error.code == ErrorCode::NO_ANSWER) {
      break;
    }
    if (error) {
      return error;
    }
  }
  if (isPaired(line)) {
    return {};
  }
  SensorInfo after; /* perhaps the base has said it in other words */
  after.number = number;
  if (Error error = askSensor(after); error) {
    return error;
  }
  if (after.is_paired && (!before.is_paired || after.serial != before.serial)) {
    return {};
  }
  return {
    ErrorCode::NOT_PAIRED, "No sensor was paired to " + place +
                             ": nobody has pressed its button or touched the magnet with it in "
                             "time, or it was not on."};
}

}  // namespace delsys_trignosdk_client
