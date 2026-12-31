/**
 * @file client.hpp
 * @brief Reads the sensors of one Trigno base through the Trigno Control Utility.
 *
 * Threads:
 *  - From connect() to disconnect() the client has one thread of its own. It reads the network and
 *    calls all your callbacks: return quickly from them.
 *  - Every function may be called from any thread. Those that wait are not possible inside a
 *    callback: there they only return WRONG_THREAD.
 */

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "delsys_trignosdk_client/types.hpp"

namespace delsys_trignosdk_client
{

/** @brief The connection to one base and its sensors. */
class Client
{
public:
  using EmgCallback = std::function<void(const Emg &)>;
  using InertialCallback = std::function<void(const InertialFrame &)>;
  using OtherCallback = std::function<void(const Others &)>;
  using ErrorCallback = std::function<void(const Error &)>;
  using WarningCallback = std::function<void(const std::string &)>;

  Client();

  /** @brief Disconnects. Do not destroy a client inside one of its own callbacks. */
  ~Client();

  Client(const Client &) = delete;
  Client & operator=(const Client &) = delete;
  Client(Client &&) = delete;
  Client & operator=(Client &&) = delete;

  /* -- Callbacks: set them before connect() ------------------------------------------------------
   *
   * The base sends the data of all sensors together. Each kind of data comes by itself, as soon as
   * it is there: the EMG does not wait for the inertial sensors. */

  /**
   * @brief Sets who gets the raw EMG of all sensors.
   * @param callback Called once for each radio frame, 74 times per second, after startStreaming().
   */
  void onEmg(EmgCallback callback);

  /**
   * @brief Sets who gets the data of the inertial sensors.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onInertial(InertialCallback callback);

  /**
   * @brief Sets who gets what is no raw EMG and no inertial data: the RMS of the EMG, an EKG, load
   * cells, goniometers, foot switches, analog inputs, triggers.
   * @param callback Called once or twice for each radio frame, see Others, after startStreaming().
   */
  void onOther(OtherCallback callback);

  /**
   * @brief Sets who hears about an error while the data comes: SILENT, STOPPED or LINK_LOST. After
   * the last two the connection has ended. The errors of a call do not come here.
   * @param callback Called once for each error.
   */
  void onError(ErrorCallback callback);

  /**
   * @brief Sets who hears about what does not stop the data, as a sensor that is silent.
   * @param callback Called once for each warning.
   */
  void onWarning(WarningCallback callback);

  /* -- Connection ------------------------------------------------------------------------------ */

  /**
   * @brief Connects, sets each sensor up, starts the data and waits until it comes.
   *
   * It waits for each answer of the base for Settings::connect_timeout at most, and then up to 5 s
   * for the data. The sensors measure until disconnect(), so the filters know the orientation when
   * the data is turned on.
   * With TriggerSettings::start it does not wait for the data.
   * @param settings All settings.
   * @return An error that says what to do, or nothing. After an error nothing is connected.
   */
  [[nodiscard]] Error connect(const Settings & settings);

  /**
   * @brief Stops the data and disconnects. It is allowed at any time, also twice. It ends a call of
   * another thread that waits.
   * @return WRONG_THREAD inside a callback, otherwise nothing.
   */
  Error disconnect();

  /**
   * @brief Says if there is a connection.
   * @return True from connect() until disconnect(), STOPPED or LINK_LOST.
   */
  [[nodiscard]] bool isConnected() const;

  /* -- Data ------------------------------------------------------------------------------------ */

  /**
   * @brief Turns the callbacks of the data on.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error startStreaming();

  /**
   * @brief Turns the callbacks of the data off. The sensors go on measuring. It waits for a
   * callback that is running: after it, no more data comes.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error stopStreaming();

  /**
   * @brief Copies the last data of one kind, also without startStreaming().
   * @tparam Data Emg, InertialFrame or Others.
   * @param data Gets it.
   * @return False without a connection, or when none has come: then `data` is as before.
   */
  template <typename Data>
  [[nodiscard]] bool getLatest(Data & data) const;

  /* -- Calibration ----------------------------------------------------------------------------- */

  /**
   * @brief Calibrates each sensor with a gyroscope: keep all still. It takes `calibration_duration`,
   * and the data goes on. It has nothing to do with the EMG.
   *
   * It measures the offset of the gyroscope, and the orientation begins again with heading 0. It
   * holds until disconnect(), or until no data comes for 0.3 s. A sensor that moved keeps its old
   * calibration.
   * @return An error with the names of the sensors that are not calibrated now, or nothing.
   */
  [[nodiscard]] Error calibrate();

  /**
   * @brief Gives the calibrations that are in use.
   * @return One for each of Settings::sensors, or nothing before connect().
   */
  [[nodiscard]] std::vector<Calibration> calibration() const;

  /* -- State ----------------------------------------------------------------------------------- */

  /**
   * @brief Says how well the base and each sensor work. Look at it regularly, for example each
   * second.
   * @return The report.
   */
  [[nodiscard]] Report report();

  /**
   * @brief Says what the base and its sensors are, also after a connect() that failed.
   * @return What the base has said.
   */
  [[nodiscard]] BaseInfo info() const;

  /* -- Without a connection -------------------------------------------------------------------- */

  /**
   * @brief Looks which sensors the base has, and asks for all that it knows about them. Nothing is
   * changed.
   * @param settings Only `address`, `command_port`, `connect_timeout` and `take_control` count.
   * @param found Gets the base with all its 16 places.
   * @return An error, or nothing. It is no error when there is no sensor.
   */
  [[nodiscard]] Error scan(const Settings & settings, BaseInfo & found);

  /**
   * @brief Pairs a sensor to a place of the base. While it waits, a person must hold the button of
   * the sensor for 3 s, or touch it with a magnet when it has none.
   * @param settings The same as for scan().
   * @param number The place, 1 to 16.
   * @param duration Longest wait for the person.
   * @param replace True: also when the place has a sensor, which loses it.
   * @return PLACE_TAKEN, NOT_PAIRED or another error, or nothing.
   */
  [[nodiscard]] Error pairSensor(
    const Settings & settings, int number, std::chrono::milliseconds duration,
    bool replace = false);

  /**
   * @brief Sends any question or command of the manual, as `SENSOR 1 TYPE?`. Never ask for sensor 0
   * or channel 0: the Trigno Control Utility is said to crash.
   * @param settings The same as for scan().
   * @param text The question or command.
   * @param answer Gets the answer; a refusal is an answer too.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error ask(
    const Settings & settings, const std::string & text, std::string & answer);

private:
  class Impl;
  std::unique_ptr<Impl> impl_; /**< keeps the thread and the network out of this header */
};

}  // namespace delsys_trignosdk_client
