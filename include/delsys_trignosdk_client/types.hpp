/**
 * @file types.hpp
 * @brief What goes in and out of the client: settings, data, errors, reports.
 *
 * All values are in SI units and rad. A value that is missing is NaN.
 */

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace delsys_trignosdk_client
{

using Clock = std::chrono::steady_clock;  /**< the clock of all data */
using Vector3 = std::array<double, 3>;    /**< x, y, z */
using Quaternion = std::array<double, 4>; /**< w, x, y, z */

inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< a missing value */
inline constexpr int kPlaces = 16; /**< places for sensors in one base, from 1 on */

/* -- Errors ------------------------------------------------------------------------------------ */

/** @brief What went wrong. */
enum class ErrorCode : std::uint8_t
{
  NONE,

  /* connect(), scan(), pairSensor() and ask() */
  BAD_SETTINGS,    /**< a setting has a value that is not possible */
  NOT_FOUND,       /**< there is no Trigno Control Utility at that address */
  NOT_ALLOWED,     /**< another program has the control of the base */
  NO_ANSWER,       /**< the base does not answer to a question */
  WRONG_ANSWER,    /**< the base refuses a command, or its answer makes no sense */
  SENSORS_MISSING, /**< a sensor is not paired, or it is off */
  NOTHING_ARRIVES, /**< the base has started, but nothing comes */
  NOT_PAIRED,      /**< nobody has finished the pairing in time */
  PLACE_TAKEN,     /**< the place has a sensor already */

  /* while the data comes, see Client::onError() */
  SILENT,    /**< a critical sensor, or all of them, send nothing any more; it can come back */
  STOPPED,   /**< the stop trigger or another program has ended the data: connect again */
  LINK_LOST, /**< the connection has ended: connect again */

  /* a call that is not possible now */
  NOT_CONNECTED,     /**< it needs a connection */
  ALREADY_CONNECTED, /**< it needs a client that is free: call disconnect() first */
  WRONG_THREAD,      /**< it waits, so it is not possible inside a callback */
  CANCELLED,         /**< disconnect() ended it */

  /* the calibration of a sensor; an error only when it is critical, see Settings */
  NO_SIGNAL,        /**< its data has no values */
  CALIBRATION_LOST, /**< no data came for a while, so calibrate it again */
  NOT_CALIBRATED,   /**< it was never calibrated; this is never an error */

  /* calibrate() */
  CALIBRATING,     /**< a calibration runs already */
  NO_GYROSCOPE,    /**< no sensor has a gyroscope in its mode */
  MOVED,           /**< a sensor was not still */
  TOO_FEW_SAMPLES, /**< a sensor sent too little */
};

/** @brief An error, or nothing. As a condition it is true when there is an error. */
struct Error
{
  ErrorCode code{ErrorCode::NONE}; /**< for a program */
  std::string message;             /**< for a person: what is wrong, and what to do */

  /** @brief True when there is an error. */
  explicit operator bool() const { return code != ErrorCode::NONE; }
};

/* -- Settings ---------------------------------------------------------------------------------- */

/** @brief The largest EMG voltage that an Avanti sensor can measure. */
enum class EmgRange : std::uint8_t
{
  KEEP, /**< as it is in the sensor */
  LOW,  /**< 5.5 mV */
  HIGH, /**< 11 mV */
};

/** @brief The filter that an Avanti sensor has for its EMG. */
enum class EmgBandwidth : std::uint8_t
{
  KEEP,   /**< as it is in the sensor */
  NARROW, /**< 20 to 450 Hz */
  WIDE,   /**< 10 to 850 Hz */
};

/** @brief One sensor that is used. */
struct SensorSettings
{
  std::string name; /**< your own, as "right_shank" */
  int number{0};    /**< its place in the base, 1 to 16 */
  int mode{64};     /**< what it measures: a number of the manual; -1: as it is in the sensor */
  EmgRange range{EmgRange::KEEP};             /**< not all modes let you choose */
  EmgBandwidth bandwidth{EmgBandwidth::KEEP}; /**< the same */
};

/**
 * @brief Who calculates the orientation. VQF and COMPLEMENTARY need a mode with both ACC and GYRO. The
 * gains of a filter are at the top of its .cpp file.
 */
enum class Filter : std::uint8_t
{
  VQF,           /**< the filter VQF: it learns the offset of the gyroscope by itself */
  COMPLEMENTARY, /**< a complementary filter: simple, and it learns nothing */
  DEVICE,        /**< the sensor itself: in the modes with an orientation in the manual, as 66 */
  NONE,          /**< nobody: the orientation is NaN */
};

/**
 * @brief How the time of the data is found.
 *
 * The base sends everything in radio frames of 13.5 ms, without a time. The last value of a radio
 * frame gets the time of the frame, and the others are before it. What the radio, Windows and the
 * network need at least is not taken off.
 */
enum class TimeSource : std::uint8_t
{
  ESTIMATE, /**< when the frame was received, as well as its number and the arrivals tell it */
  ARRIVAL,  /**< when the frame arrived at this computer */
};

/** @brief The trigger inputs of the base. */
struct TriggerSettings
{
  bool start{false}; /**< the data begins with the start trigger, and not with connect() */
  bool stop{false};  /**< the stop trigger ends the data */
};

/** @brief All settings of the client. */
struct Settings
{
  std::string address; /**< of the computer with the Trigno Control Utility, as 192.168.1.10 */
  std::vector<SensorSettings> sensors; /**< the sensors that are used; one is enough */

  std::chrono::milliseconds connect_timeout{8000}; /**< longest wait for the base, and an answer */
  std::chrono::milliseconds lost_timeout{1000}; /**< a sensor is lost after so long without data */
  bool take_control{false}; /**< takes the control of the base from another program */

  /**
   * @brief What must work: "all", "none", or the names of some sensors.
   *
   * Without such a sensor connect() fails. When it is lost later, or its calibration, it is an error.
   * What is not critical is only a warning in report(). Without any sensor it is always an error.
   */
  std::vector<std::string> critical{"all"};

  TimeSource time_source{TimeSource::ESTIMATE}; /**< how the time of the data is found */

  bool inertial{true}; /**< false: only the EMG and the rest are used, onInertial() is not called */
  std::chrono::milliseconds calibration_duration{3000}; /**< how long it measures, 0.5 to 30 s */
  Filter filter{Filter::VQF};                           /**< who calculates the orientation */
  bool magnetometer{false}; /**< only for VQF: heading from the magnetometer, if the mode has one */

  TriggerSettings trigger; /**< the trigger inputs of the base */

  /**
   * @brief The fixed rates that the base has for old programs, whatever the modes: EMG at 2000 Hz, or
   * at 1111 Hz without `upsampling`, and all the rest at 148 Hz. False: the EMG at the rate of the
   * sensor with the fastest EMG, and the rest at that of the fastest one there.
   */
  bool backwards_compatibility{false};
  bool upsampling{true}; /**< it only counts with `backwards_compatibility` */

  int command_port{50040}; /**< of the Trigno Control Utility, for the questions */
  int emg_port{50043};     /**< the same, for the EMG */
  int aux_port{50044};     /**< the same, for all the rest */
  int first_index{-1};     /**< STARTINDEX of the first place: 0 or 1; -1: connect() finds it out */
};

/**
 * @brief Finds a setting with a value that is not possible. connect() does this too.
 * @param settings The settings. An empty list of sensors is no error here, only for connect().
 * @return BAD_SETTINGS with the name of the setting and what is possible, or nothing.
 */
[[nodiscard]] Error check(const Settings & settings);

/* -- Data -------------------------------------------------------------------------------------- */

/** @brief The EMG of one electrode in one radio frame. */
struct EmgChannel
{
  std::size_t sensor{0};       /**< its place in Settings::sensors */
  std::size_t channel{0};      /**< which one of the sensor; a Duo has two, a Quattro four */
  std::vector<double> voltage; /**< [V]; all NaN when the radio has lost them */
};

/** @brief The EMG of all sensors in one radio frame. */
struct Emg
{
  Clock::time_point time;           /**< of the first value, see TimeSource */
  double rate{0.0};                 /**< value i was measured i / rate after `time` [Hz] */
  std::vector<EmgChannel> channels; /**< in the order of the settings */
};

/** @brief What one inertial sensor measured. A missing value is NaN. */
struct Inertial
{
  Vector3 acceleration{kNaN, kNaN, kNaN};     /**< with gravity: up when at rest [m/s^2] */
  Vector3 angular_velocity{kNaN, kNaN, kNaN}; /**< without the offset, see Calibration [rad/s] */
  Vector3 magnetic_field{kNaN, kNaN, kNaN};   /**< only in the modes that have it [T] */
  Quaternion orientation{kNaN, kNaN, kNaN, kNaN}; /**< of the sensor in a fixed frame, z up */
  Clock::time_point start;  /**< when the filter began this orientation, always with heading 0 */
  bool is_at_rest{false};   /**< the filter says that it is still */
  bool is_disturbed{false}; /**< the filter ignores the magnetometer now */
};

/** @brief What the inertial sensor of one Trigno measured at one moment. */
struct InertialSample : Inertial
{
  std::size_t sensor{0}; /**< its place in Settings::sensors */
};

/** @brief All inertial sensors at one moment. A radio frame has several of them. */
struct InertialFrame
{
  Clock::time_point time;              /**< see TimeSource; later than the one before */
  std::vector<InertialSample> sensors; /**< in the order of the settings */
};

/** @brief What one channel of a sensor measures. */
enum class ChannelKind : std::uint8_t
{
  EMG,              /**< the raw EMG */
  EMG_RMS,          /**< the sensor has calculated the RMS of its EMG */
  EKG,              /**< an electrocardiogram */
  LOAD,             /**< a load cell */
  ANGLE,            /**< a goniometer */
  FOOT_SWITCH,      /**< a force sensitive resistor */
  ANALOG,           /**< the analog input adapter */
  TRIGGER,          /**< the trigger adapter */
  ACCELERATION,     /**< one axis of the accelerometer */
  ANGULAR_VELOCITY, /**< one axis of the gyroscope */
  MAGNETIC_FIELD,   /**< one axis of the magnetometer */
  ORIENTATION,      /**< w, x, y or z of what the sensor calculates itself, see Filter::DEVICE */
  OTHER,            /**< something else */
};

/** @brief One channel that is neither raw EMG nor of the inertial sensor, in one radio frame. */
struct OtherChannel
{
  std::size_t sensor{0};  /**< its place in Settings::sensors */
  std::size_t channel{0}; /**< its place in SensorInfo::channels */
  ChannelKind kind{ChannelKind::OTHER};
  std::vector<double> values; /**< in SI units, or as they are if the unit is unknown */
};

/**
 * @brief The channels that are neither raw EMG nor of an inertial sensor, in one radio frame.
 *
 * The base sends the first channel of a sensor on another connection than the rest. So a sensor
 * with several, as foot switches, comes in two parts with the same time.
 */
struct Others
{
  Clock::time_point time;             /**< of the first value, see TimeSource */
  double rate{0.0};                   /**< value i was measured i / rate after `time` [Hz] */
  std::vector<OtherChannel> channels; /**< in the order of the settings */
};

/**
 * @brief The calibration of one sensor, from calibrate(). After 0.3 s without data it is lost, and
 * this is empty again.
 */
struct Calibration
{
  bool is_done{false};                        /**< false: it is not calibrated */
  Vector3 offset{};                           /**< what the still gyroscope showed [rad/s] */
  std::chrono::system_clock::time_point time; /**< when it was measured */
};

/* -- State of the base and of the sensors ------------------------------------------------------ */

/** @brief How well it works. */
enum class Health : std::uint8_t
{
  GOOD,    /**< it works */
  WARNING, /**< it works, but a person should look at it */
  ERROR,   /**< there is no data, or something critical does not work */
};

/** @brief How well one sensor works. The numbers count since connect(). */
struct SensorReport
{
  std::string name;          /**< your own */
  int number{0};             /**< its place in the base */
  bool is_connected{false};  /**< it sends data */
  double rate{kNaN};         /**< its radio frames per second, over the last 2 s; NaN before [Hz] */
  double age{kNaN};          /**< time since its last radio frame arrived [s] */
  std::uint64_t received{0}; /**< its radio frames that arrived */
};

/** @brief How well all of it works. The numbers count since connect(). */
struct Report
{
  Health health{Health::ERROR};      /**< good, or not */
  std::string message;               /**< why, in a short sentence */
  std::string warning;               /**< the part of it that a person should look at, or nothing */
  double rate{kNaN};                 /**< the lowest one of the sensors that send [Hz] */
  bool waits_for_trigger{false};     /**< the start trigger has not come yet */
  std::uint64_t callback_errors{0};  /**< exceptions that came out of your callbacks */
  std::string callback_error;        /**< text of the last one */
  std::vector<SensorReport> sensors; /**< in the order of Settings::sensors */
};

/** @brief What the base says about one channel. */
struct ChannelInfo
{
  ChannelKind kind{ChannelKind::OTHER};
  std::string unit;  /**< in the words of the base */
  double rate{kNaN}; /**< of the sensor itself; that of the data can be higher [Hz] */
  double gain{kNaN}; /**< only scan() asks for it, and for the rate of all but the EMG */
};

/** @brief What the base says about one sensor. */
struct SensorInfo
{
  std::string name;      /**< your own; empty after scan() */
  int number{0};         /**< its place in the base */
  bool is_paired{false}; /**< the place has a sensor */
  bool is_on{false};     /**< and it is on; when not, the rest is empty */
  std::string type;      /**< as "Trigno Avanti" */
  std::string serial;
  std::string firmware;              /**< version of the program in it */
  int mode{-1};                      /**< a number of the manual; -1: not known */
  std::string mode_text;             /**< the same in the words of the base */
  double emg_range{kNaN};            /**< the largest EMG voltage that it can measure [V] */
  double high_pass{kNaN};            /**< lower limit of its EMG filter [Hz] */
  double low_pass{kNaN};             /**< upper limit of its EMG filter [Hz] */
  std::vector<ChannelInfo> channels; /**< first those for EMG, then the others */
};

/** @brief The base and its sensors. */
struct BaseInfo
{
  std::string version;             /**< of the Trigno Control Utility */
  std::string serial;              /**< serial number of the base */
  std::string firmware;            /**< version of the program in it */
  double frame_interval{kNaN};     /**< time between two radio frames [s] */
  double emg_rate{0.0};            /**< of Emg [Hz] */
  double inertial_rate{0.0};       /**< of InertialFrame [Hz] */
  double answer_time{kNaN};        /**< the mean time that the base needed for an answer [s] */
  std::vector<SensorInfo> sensors; /**< as Settings::sensors; from scan(): all 16 places */
};

}  // namespace delsys_trignosdk_client
