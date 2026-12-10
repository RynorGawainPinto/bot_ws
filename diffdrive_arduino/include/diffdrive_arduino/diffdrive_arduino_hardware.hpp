#ifndef DIFFDRIVE_ARDUINO__DIFFDRIVE_ARDUINO_HARDWARE_HPP_
#define DIFFDRIVE_ARDUINO__DIFFDRIVE_ARDUINO_HARDWARE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

#include "diffdrive_arduino/arduino_serial.hpp"
#include "hardware_interface/hardware_component_interface.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace diffdrive_arduino
{

class DiffDriveArduinoHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool wait_for_firmware();
  std::array<int64_t, 2> read_encoders();
  void send_motor_command(int left_pwm, int right_pwm);
  static std::array<int64_t, 2> parse_encoder_response(const std::string & response);
  static int command_to_pwm(double velocity, double radians_per_count, double loop_rate);

  ArduinoSerial serial_;
  std::string left_wheel_name_;
  std::string right_wheel_name_;
  std::string device_;
  int baud_rate_{57600};
  int timeout_ms_{10};
  int encoder_counts_per_rev_{0};
  double loop_rate_{30.0};
  double radians_per_count_{0.0};
  std::array<double, 2> positions_{0.0, 0.0};
};

}  // namespace diffdrive_arduino

#endif  // DIFFDRIVE_ARDUINO__DIFFDRIVE_ARDUINO_HARDWARE_HPP_
