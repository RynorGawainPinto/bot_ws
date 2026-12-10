#ifndef DIFFDRIVE_ARDUINO__ARDUINO_SERIAL_HPP_
#define DIFFDRIVE_ARDUINO__ARDUINO_SERIAL_HPP_

#include <chrono>
#include <stdexcept>
#include <string>

namespace diffdrive_arduino
{

class ArduinoError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class ArduinoSerial
{
public:
  ArduinoSerial() = default;
  ~ArduinoSerial();

  ArduinoSerial(const ArduinoSerial &) = delete;
  ArduinoSerial & operator=(const ArduinoSerial &) = delete;

  void open(
    const std::string & device, int baud_rate,
    std::chrono::milliseconds timeout);
  void close() noexcept;
  bool is_open() const noexcept;
  std::string transact(const std::string & command) const;

private:
  int fd_{-1};
  std::chrono::milliseconds timeout_{10};
};

}  // namespace diffdrive_arduino

#endif  // DIFFDRIVE_ARDUINO__ARDUINO_SERIAL_HPP_
