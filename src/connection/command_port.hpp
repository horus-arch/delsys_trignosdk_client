/**
 * @file command_port.hpp
 * @brief Questions and commands for the Trigno Control Utility, and its answers.
 */

#pragma once

#include <functional>
#include <optional>
#include <string>

#include "connection/tcp_port.hpp"

namespace delsys_trignosdk_client
{

/** @brief Asks one question after the other. Every wait has an end. */
class CommandPort
{
public:
  /**
   * @brief Makes a port that is closed.
   * @param network What it shares with the data ports; it must live longer.
   * @param is_cancelled When it says true, every wait ends.
   */
  CommandPort(Network & network, std::function<bool()> is_cancelled);

  /**
   * @brief Connects, and finds out if this program has the control of the base. After the data was
   * on, the base gives the control back only some seconds later: then this waits for it.
   * @param settings The address, the port, `connect_timeout` and `take_control`.
   * @param needs_control True: without the control it is an error.
   * @return NOT_FOUND, NO_ANSWER, NOT_ALLOWED or another error, or nothing.
   */
  Error open(const Settings & settings, bool needs_control);

  /** @brief Says goodbye, which also stops the data, and disconnects. */
  void close();

  /* -- Questions: an error, or nothing. The base must answer within `connect_timeout`. -- */

  /**
   * @brief Asks anything.
   * @param text The question or command.
   * @param answer Gets the answer; a refusal is one too.
   * @return An error, or nothing.
   */
  Error ask(const std::string & text, std::string & answer);

  /**
   * @brief Sends a command that must work.
   * @param text The command.
   * @return WRONG_ANSWER when the base refuses it, or another error, or nothing.
   */
  Error command(const std::string & text);

  /**
   * @brief Asks what not every base and every sensor knows.
   * @param question The question.
   * @param answer Gets the answer; empty when the base refuses.
   * @return An error, or nothing.
   */
  Error askOptional(const std::string & question, std::string & answer);

  /**
   * @brief Asks for a number.
   * @param question The question.
   * @param value Gets it.
   * @return WRONG_ANSWER when it is none, or another error, or nothing.
   */
  Error askNumber(const std::string & question, double & value);

  /**
   * @brief Asks for a whole number.
   * @param question The question.
   * @param lowest The lowest that is possible.
   * @param highest The highest that is possible.
   * @param value Gets it.
   * @return WRONG_ANSWER when it is not possible, or another error, or nothing.
   */
  Error askCount(const std::string & question, int lowest, int highest, int & value);

  /**
   * @brief Asks for a yes or a no.
   * @param question The question.
   * @param value Gets true for yes.
   * @return WRONG_ANSWER when it is neither, or another error, or nothing.
   */
  Error askYesOrNo(const std::string & question, bool & value);

  /* -- What the base says without a question -- */

  /**
   * @brief Waits for the next line.
   * @param until Ends the wait.
   * @param line Gets it.
   * @return NO_ANSWER when none comes, LINK_LOST or CANCELLED, or nothing.
   */
  Error readLine(Clock::time_point until, std::string & line);

  /**
   * @brief Says if there is something new. It does not wait.
   * @return True when hasStopped() or lost() can have changed.
   */
  [[nodiscard]] bool hasNews() const { return port_.hasBytes() || !port_.isOpen(); }

  /**
   * @brief Looks if the base has said that the data has ended. Every other line is thrown away.
   * @return True once for each time.
   */
  bool hasStopped();

  /**
   * @brief Says if the connection has ended.
   * @return LINK_LOST with the reason, or nothing.
   */
  [[nodiscard]] Error lost() const;

  /**
   * @brief Says how fast the base answers.
   * @return The mean time for all questions until now [s]; NaN before the first.
   */
  [[nodiscard]] double answerTime() const;

private:
  /**
   * @brief Takes the next line that has arrived.
   * @return The line, without its end; nothing when none is complete.
   */
  std::optional<std::string> takeLine();

  /**
   * @brief Asks for the control of the base.
   * @param take_control True: takes it from another program.
   * @param needs_control True: without the control it is an error.
   * @return An error, or nothing.
   */
  Error askForControl(bool take_control, bool needs_control);

  Network & network_; /**< waits for this port, and for the data ports */
  std::function<bool()> is_cancelled_;
  TcpPort port_;
  std::chrono::milliseconds longest_wait_{0}; /**< for one answer */
  bool has_control_{false};                   /**< only then goodbye may stop the data */
  bool has_stopped_{false};
  std::string text_;         /**< what has arrived, but is not taken as a line */
  int answers_{0};           /**< how many came */
  Clock::duration waited_{}; /**< for all of them together */
};

}  // namespace delsys_trignosdk_client
