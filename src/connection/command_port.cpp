/**
 * @file command_port.cpp
 * @brief Questions and commands for the Trigno Control Utility, and its answers.
 */

#include "connection/command_port.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

#include "connection/answers.hpp"

namespace delsys_trignosdk_client
{
namespace
{

constexpr std::chrono::milliseconds kGoodbye{1000}; /**< longest wait for the answer to QUIT */
constexpr std::chrono::milliseconds kRelease{5000}; /**< longest wait for the control, see open() */
constexpr std::chrono::milliseconds kPause{100};    /**< between two questions for the control */
constexpr const char * kEnd = "\r\n\r\n";           /**< after each question */

}  // namespace

CommandPort::CommandPort(Network & network, std::function<bool()> is_cancelled)
: network_(network), is_cancelled_(std::move(is_cancelled)), port_(network)
{
}

/* -- The connection ---------------------------------------------------------------------------- */

Error CommandPort::open(const Settings & settings, bool needs_control)
{
  close();
  text_.clear();
  has_stopped_ = false;
  answers_ = 0;
  waited_ = {};
  longest_wait_ = settings.connect_timeout;
  const Clock::time_point until = Clock::now() + longest_wait_;
  Error error = port_.open(settings.address, settings.command_port, until, is_cancelled_);
  if (error) {
    return error;
  }
  std::string greeting;
  error = readLine(until, greeting);
  if (error.code == ErrorCode::NO_ANSWER) {
    error.message = "Something is at " + settings.address + ", port " +
                    std::to_string(settings.command_port) +
                    ", but it does not greet as the Trigno Control Utility does.";
  }
  return error ? error : askForControl(settings.take_control, needs_control);
}

Error CommandPort::askForControl(bool take_control, bool needs_control)
{
  const Clock::time_point until = Clock::now() + std::min(longest_wait_, kRelease);
  std::string answer;
  Error error = askOptional("MASTER?", answer);
  while (!error && needs_control && !take_control && !yesOrNo(answer).value_or(true) &&
         Clock::now() < until) {
    if (network_.wait(Clock::now() + kPause, is_cancelled_)) {
      return {ErrorCode::CANCELLED, "disconnect() was called."};
    }
    error = askOptional("MASTER?", answer);
  }
  if (error) {
    return error;
  }
  has_control_ = yesOrNo(answer).value_or(true); /* without an answer the commands will tell */
  if (has_control_) {
    return {};
  }
  if (take_control) {
    error = command("MASTER");
    has_control_ = !error;
    return error;
  }
  if (!needs_control) {
    return {};
  }
  return {
    ErrorCode::NOT_ALLOWED,
    "Another program has the control of the base. Close it, or set take_control. After a lost "
    "connection it can be the old one of this program: then also restart the Trigno Control "
    "Utility."};
}

void CommandPort::close()
{
  if (port_.isOpen() && has_control_) {
    port_.write(std::string("QUIT") + kEnd);
    network_.wait(Clock::now() + kGoodbye, [this] {
      for (std::optional<std::string> line = takeLine(); line; line = takeLine()) {
        if (hasWord(*line, "BYE")) {
          return true;
        }
      }
      return !port_.isOpen();
    });
  }
  port_.close();
  has_control_ = false;
}

/* -- Questions --------------------------------------------------------------------------------- */

Error CommandPort::ask(const std::string & text, std::string & answer)
{
  while (takeLine()) { /* what comes without a question is no answer */
  }
  const Clock::time_point begin = Clock::now();
  port_.write(text + kEnd);
  Error error = readLine(begin + longest_wait_, answer);
  if (error.code == ErrorCode::NO_ANSWER) {
    error.message = "The base does not answer to \"" + text + "\".";
  }
  if (!error) {
    ++answers_;
    waited_ += Clock::now() - begin;
  }
  return error;
}

Error CommandPort::command(const std::string & text)
{
  std::string answer;
  if (Error error = ask(text, answer); error) {
    return error;
  }
  if (isRefusal(answer)) {
    return {ErrorCode::WRONG_ANSWER, "The base refuses \"" + text + "\". It says: " + answer + "."};
  }
  return {};
}

Error CommandPort::askOptional(const std::string & question, std::string & answer)
{
  Error error = ask(question, answer);
  if (error || isRefusal(answer)) {
    answer.clear();
  }
  return error;
}

Error CommandPort::askNumber(const std::string & question, double & value)
{
  std::string answer;
  if (Error error = ask(question, answer); error) {
    return error;
  }
  const std::optional<double> result = number(answer);
  if (!result) {
    return {
      ErrorCode::WRONG_ANSWER,
      "The base answers \"" + answer + "\" to \"" + question + "\". That is no number."};
  }
  value = *result;
  return {};
}

Error CommandPort::askCount(const std::string & question, int lowest, int highest, int & value)
{
  double result = 0.0;
  if (Error error = askNumber(question, result); error) {
    return error;
  }
  if (result < lowest || result > highest || result != std::floor(result)) {
    return {
      ErrorCode::WRONG_ANSWER, "The base answers " + std::to_string(result) + " to \"" + question +
                                 "\". Possible is " + std::to_string(lowest) + " to " +
                                 std::to_string(highest) + "."};
  }
  value = static_cast<int>(result);
  return {};
}

Error CommandPort::askYesOrNo(const std::string & question, bool & value)
{
  std::string answer;
  if (Error error = ask(question, answer); error) {
    return error;
  }
  const std::optional<bool> result = yesOrNo(answer);
  if (!result) {
    return {
      ErrorCode::WRONG_ANSWER,
      "The base answers \"" + answer + "\" to \"" + question + "\". That is no yes and no no."};
  }
  value = *result;
  return {};
}

/* -- Lines ------------------------------------------------------------------------------------- */

Error CommandPort::readLine(Clock::time_point until, std::string & line)
{
  std::optional<std::string> found;
  network_.wait(until, [&] {
    found = takeLine();
    return found || is_cancelled_() || !port_.isOpen();
  });
  if (found) {
    line = *found;
    return {};
  }
  if (is_cancelled_()) {
    return {ErrorCode::CANCELLED, "disconnect() was called."};
  }
  return port_.isOpen() ? Error{ErrorCode::NO_ANSWER, "The base says nothing."} : lost();
}

std::optional<std::string> CommandPort::takeLine()
{
  const Bytes bytes = port_.take();
  text_.append(bytes.begin(), bytes.end());
  for (std::size_t end = text_.find('\n'); end != std::string::npos; end = text_.find('\n')) {
    std::string line = text_.substr(0, end);
    text_.erase(0, end + 1);
    line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
    if (hasWord(line, "STOPPED")) {
      has_stopped_ = true;
    } else if (!line.empty()) {
      return line;
    }
  }
  return std::nullopt;
}

bool CommandPort::hasStopped()
{
  while (takeLine()) {
  }
  return std::exchange(has_stopped_, false);
}

Error CommandPort::lost() const
{
  if (port_.isOpen()) {
    return {};
  }
  return {
    ErrorCode::LINK_LOST, "The connection to the Trigno Control Utility has ended (" +
                            port_.reason() + "). Is it still open?"};
}

double CommandPort::answerTime() const
{
  return answers_ == 0 ? kNaN : std::chrono::duration<double>(waited_).count() / answers_;
}

}  // namespace delsys_trignosdk_client
