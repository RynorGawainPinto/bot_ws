#include "diffdrive_arduino/arduino_serial.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstdint>

namespace diffdrive_arduino
{
namespace
{

speed_t baud_constant(int baud_rate)
{
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default:
      throw ArduinoError("Unsupported serial baud rate: " + std::to_string(baud_rate));
  }
}

std::string system_error(const std::string & action)
{
  return action + ": " + std::strerror(errno);
}

int poll_timeout(
  const std::chrono::steady_clock::time_point & deadline)
{
  const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
    deadline - std::chrono::steady_clock::now()).count();
  if (remaining <= 0) {
    return 0;
  }
  return static_cast<int>(std::min<int64_t>(remaining + 1, 2147483647));
}

void wait_for(
  int fd, short events,
  const std::chrono::steady_clock::time_point & deadline,
  const std::string & operation)
{
  pollfd descriptor{fd, events, 0};
  while (true) {
    const int result = ::poll(&descriptor, 1, poll_timeout(deadline));
    if (result > 0) {
      if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        throw ArduinoError("Serial " + operation + " failed: device disconnected");
      }
      if (descriptor.revents & events) {
        return;
      }
      continue;
    }
    if (result == 0) {
      throw ArduinoError("Serial " + operation + " timed out");
    }
    if (errno != EINTR) {
      throw ArduinoError(system_error("Serial poll failed"));
    }
  }
}

}  // namespace

ArduinoSerial::~ArduinoSerial()
{
  close();
}

void ArduinoSerial::open(
  const std::string & device, int baud_rate,
  std::chrono::milliseconds timeout)
{
  close();
  if (timeout.count() <= 0) {
    throw ArduinoError("Serial timeout must be greater than zero");
  }

  const speed_t speed = baud_constant(baud_rate);
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    throw ArduinoError(system_error("Could not open serial device " + device));
  }

  termios settings{};
  if (::tcgetattr(fd_, &settings) != 0) {
    const std::string error = system_error("Could not read serial settings");
    close();
    throw ArduinoError(error);
  }
  ::cfmakeraw(&settings);
  settings.c_cflag &= static_cast<tcflag_t>(~(PARENB | CSTOPB | CSIZE));
  settings.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD);
  settings.c_cc[VMIN] = 0;
  settings.c_cc[VTIME] = 0;
  if (::cfsetispeed(&settings, speed) != 0 || ::cfsetospeed(&settings, speed) != 0 ||
      ::tcsetattr(fd_, TCSANOW, &settings) != 0)
  {
    const std::string error = system_error("Could not configure serial device " + device);
    close();
    throw ArduinoError(error);
  }

  if (::tcflush(fd_, TCIOFLUSH) != 0) {
    const std::string error = system_error("Could not flush serial device " + device);
    close();
    throw ArduinoError(error);
  }
  timeout_ = timeout;
}

void ArduinoSerial::close() noexcept
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool ArduinoSerial::is_open() const noexcept
{
  return fd_ >= 0;
}

std::string ArduinoSerial::transact(const std::string & command) const
{
  if (!is_open()) {
    throw ArduinoError("Serial device is not open");
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout_;
  const std::string request = command + '\r';
  std::size_t written = 0;
  while (written < request.size()) {
    wait_for(fd_, POLLOUT, deadline, "write");
    const ssize_t count = ::write(fd_, request.data() + written, request.size() - written);
    if (count > 0) {
      written += static_cast<std::size_t>(count);
    } else if (count < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
      throw ArduinoError(system_error("Serial write failed"));
    }
  }

  std::string response;
  response.reserve(32);
  while (response.size() < 80) {
    wait_for(fd_, POLLIN, deadline, "read");
    char character = '\0';
    const ssize_t count = ::read(fd_, &character, 1);
    if (count == 1) {
      if (character == '\n') {
        if (!response.empty() && response.back() == '\r') {
          response.pop_back();
        }
        return response;
      }
      response.push_back(character);
    } else if (count < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
      throw ArduinoError(system_error("Serial read failed"));
    }
  }
  throw ArduinoError("Arduino response exceeded 79 bytes");
}

}  // namespace diffdrive_arduino
