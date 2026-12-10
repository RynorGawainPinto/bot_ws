#include "diffdrive_arduino/diffdrive_arduino_hardware.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <sstream>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace diffdrive_arduino
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

const std::string & required_parameter(
  const hardware_interface::HardwareInfo & info, const std::string & name)
{
  const auto found = info.hardware_parameters.find(name);
  if (found == info.hardware_parameters.end() || found->second.empty()) {
    throw std::invalid_argument("Missing hardware parameter '" + name + "'");
  }
  return found->second;
}

int parse_integer(const std::string & value, const std::string & name)
{
  int parsed = 0;
  const auto result = std::from_chars(value.data(), value.data() + value.size(), parsed);
  if (result.ec != std::errc{} || result.ptr != value.data() + value.size()) {
    throw std::invalid_argument("Invalid integer for hardware parameter '" + name + "'");
  }
  return parsed;
}

double parse_positive_double(const std::string & value, const std::string & name)
{
  std::size_t parsed_characters = 0;
  const double parsed = std::stod(value, &parsed_characters);
  if (parsed_characters != value.size() || !std::isfinite(parsed) || parsed <= 0.0) {
    throw std::invalid_argument("Invalid positive number for hardware parameter '" + name + "'");
  }
  return parsed;
}

}  // namespace

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  const auto result = hardware_interface::SystemInterface::on_init(params);
  if (result != hardware_interface::CallbackReturn::SUCCESS) {
    return result;
  }

  try {
    left_wheel_name_ = required_parameter(info_, "left_wheel_name");
    right_wheel_name_ = required_parameter(info_, "right_wheel_name");
    device_ = required_parameter(info_, "device");
    baud_rate_ = parse_integer(required_parameter(info_, "baud_rate"), "baud_rate");
    timeout_ms_ = parse_integer(required_parameter(info_, "timeout_ms"), "timeout_ms");
    encoder_counts_per_rev_ = parse_integer(
      required_parameter(info_, "enc_counts_per_rev"), "enc_counts_per_rev");
    loop_rate_ = parse_positive_double(required_parameter(info_, "loop_rate"), "loop_rate");
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(get_logger(), "Invalid hardware configuration: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  } catch (const std::out_of_range & error) {
    RCLCPP_ERROR(get_logger(), "Hardware configuration value out of range: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (baud_rate_ <= 0 || timeout_ms_ <= 0 || encoder_counts_per_rev_ <= 0 ||
      left_wheel_name_ == right_wheel_name_)
  {
    RCLCPP_ERROR(get_logger(), "Invalid serial or wheel configuration");
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (2.0 * timeout_ms_ >= 1000.0 / loop_rate_) {
    RCLCPP_ERROR(
      get_logger(),
      "timeout_ms (%d) must allow both serial transactions to fit within the %.2f ms control period",
      timeout_ms_, 1000.0 / loop_rate_);
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto left_joint = std::find_if(
    info_.joints.begin(), info_.joints.end(),
    [this](const auto & joint) { return joint.name == left_wheel_name_; });
  const auto right_joint = std::find_if(
    info_.joints.begin(), info_.joints.end(),
    [this](const auto & joint) { return joint.name == right_wheel_name_; });
  if (left_joint == info_.joints.end() || right_joint == info_.joints.end()) {
    RCLCPP_ERROR(get_logger(), "Configured wheel joint names are absent from ros2_control joints");
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto has_state_interface = [](const auto & joint, const std::string & interface_name) {
    return std::any_of(
      joint.state_interfaces.begin(), joint.state_interfaces.end(),
      [&interface_name](const auto & interface) { return interface.name == interface_name; });
  };
  const auto has_command_interface = [](const auto & joint, const std::string & interface_name) {
    return std::any_of(
      joint.command_interfaces.begin(), joint.command_interfaces.end(),
      [&interface_name](const auto & interface) { return interface.name == interface_name; });
  };
  for (const auto * joint : {&*left_joint, &*right_joint}) {
    if (!has_state_interface(*joint, hardware_interface::HW_IF_POSITION) ||
        !has_state_interface(*joint, hardware_interface::HW_IF_VELOCITY) ||
        !has_command_interface(*joint, hardware_interface::HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(
        get_logger(), "Joint %s must have velocity command and position/velocity state interfaces",
        joint->name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  radians_per_count_ = 2.0 * kPi / static_cast<double>(encoder_counts_per_rev_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    serial_.open(device_, baud_rate_, std::chrono::milliseconds(timeout_ms_));
    if (!wait_for_firmware()) {
      RCLCPP_ERROR(
        get_logger(), "No valid encoder response from Arduino on %s within 2500 ms", device_.c_str());
      serial_.close();
      return hardware_interface::CallbackReturn::ERROR;
    }
    const auto counts = read_encoders();
    positions_[0] = counts[0] * radians_per_count_;
    positions_[1] = counts[1] * radians_per_count_;
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Arduino configuration failed: %s", error.what());
    serial_.close();
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "Connected to Arduino on %s at %d baud", device_.c_str(), baud_rate_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  try {
    const bool left_command_zeroed = get_command_interface_handle(
      left_wheel_name_ + "/" + hardware_interface::HW_IF_VELOCITY)->set_value(0.0);
    const bool right_command_zeroed = get_command_interface_handle(
      right_wheel_name_ + "/" + hardware_interface::HW_IF_VELOCITY)->set_value(0.0);
    if (!left_command_zeroed || !right_command_zeroed) {
      throw ArduinoError("Could not initialize wheel velocity commands to zero");
    }
    send_motor_command(0, 0);
    const auto counts = read_encoders();
    positions_[0] = counts[0] * radians_per_count_;
    positions_[1] = counts[1] * radians_per_count_;
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Could not safely activate Arduino hardware: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "Arduino hardware activated with zero motor output");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  try {
    send_motor_command(0, 0);
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Could not send zero motor command during deactivation: %s",
      error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  serial_.close();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_error(
  const rclcpp_lifecycle::State &)
{
  if (!serial_.is_open()) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  bool stopped = false;
  try {
    send_motor_command(0, 0);
    stopped = true;
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Could not send emergency zero command: %s", error.what());
  }
  serial_.close();
  return stopped ? hardware_interface::CallbackReturn::SUCCESS :
         hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn DiffDriveArduinoHardware::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  if (!serial_.is_open()) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  bool stopped = false;
  try {
    send_motor_command(0, 0);
    stopped = true;
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Could not send zero command during shutdown: %s", error.what());
  }
  serial_.close();
  return stopped ? hardware_interface::CallbackReturn::SUCCESS :
         hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::return_type DiffDriveArduinoHardware::read(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  try {
    const auto new_counts = read_encoders();
    const double elapsed = period.seconds();
    for (std::size_t index = 0; index < new_counts.size(); ++index) {
      const double new_position = new_counts[index] * radians_per_count_;
      const std::string & joint = index == 0 ? left_wheel_name_ : right_wheel_name_;
      const double velocity = elapsed > 0.0 ? (new_position - positions_[index]) / elapsed : 0.0;
      const auto position_handle = get_state_interface_handle(
        joint + "/" + hardware_interface::HW_IF_POSITION);
      const auto velocity_handle = get_state_interface_handle(
        joint + "/" + hardware_interface::HW_IF_VELOCITY);
      if (!position_handle->set_value(new_position) || !velocity_handle->set_value(velocity)) {
        RCLCPP_ERROR(get_logger(), "Could not update state interfaces for %s", joint.c_str());
        return hardware_interface::return_type::ERROR;
      }
      positions_[index] = new_position;
    }
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Arduino read failed: %s", error.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffDriveArduinoHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  try {
    const auto left_command = get_command_interface_handle(
      left_wheel_name_ + "/" + hardware_interface::HW_IF_VELOCITY)->get_optional<double>();
    const auto right_command = get_command_interface_handle(
      right_wheel_name_ + "/" + hardware_interface::HW_IF_VELOCITY)->get_optional<double>();
    if (!left_command || !right_command) {
      RCLCPP_ERROR(get_logger(), "Could not read wheel velocity command interfaces");
      return hardware_interface::return_type::ERROR;
    }
    send_motor_command(
      command_to_pwm(std::isnan(*left_command) ? 0.0 : *left_command,
        radians_per_count_, loop_rate_),
      command_to_pwm(std::isnan(*right_command) ? 0.0 : *right_command,
        radians_per_count_, loop_rate_));
  } catch (const ArduinoError & error) {
    RCLCPP_ERROR(get_logger(), "Arduino write failed: %s", error.what());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

bool DiffDriveArduinoHardware::wait_for_firmware()
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
  while (std::chrono::steady_clock::now() < deadline) {
    try {
      static_cast<void>(parse_encoder_response(serial_.transact("e")));
      return true;
    } catch (const ArduinoError &) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  return false;
}

std::array<int64_t, 2> DiffDriveArduinoHardware::read_encoders()
{
  return parse_encoder_response(serial_.transact("e"));
}

void DiffDriveArduinoHardware::send_motor_command(int left_pwm, int right_pwm)
{
  std::ostringstream command;
  command << "o " << left_pwm << ' ' << right_pwm;
  const std::string response = serial_.transact(command.str());
  if (response != "OK") {
    throw ArduinoError("Unexpected motor command response: '" + response + "'");
  }
}

std::array<int64_t, 2> DiffDriveArduinoHardware::parse_encoder_response(
  const std::string & response)
{
  std::istringstream input(response);
  std::array<int64_t, 2> counts{};
  std::string extra;
  if (!(input >> counts[0] >> counts[1]) || (input >> extra)) {
    throw ArduinoError("Invalid encoder response: '" + response + "'");
  }
  return counts;
}

int DiffDriveArduinoHardware::command_to_pwm(
  double velocity, double radians_per_count, double loop_rate)
{
  if (!std::isfinite(velocity)) {
    throw ArduinoError("Received a non-finite wheel velocity command");
  }
  const double count_rate = velocity / radians_per_count / loop_rate;
  return static_cast<int>(std::lround(std::clamp(count_rate, -255.0, 255.0)));
}

}  // namespace diffdrive_arduino

PLUGINLIB_EXPORT_CLASS(
  diffdrive_arduino::DiffDriveArduinoHardware,
  hardware_interface::SystemInterface)
