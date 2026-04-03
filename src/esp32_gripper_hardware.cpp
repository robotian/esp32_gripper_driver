#include "esp32_gripper_driver/esp32_gripper_hardware.hpp"
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>
#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace esp32_gripper_driver
{

hardware_interface::CallbackReturn Esp32GripperHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 1. Read parameters from URDF
  // We expect: <param name="device">/dev/ttyUSB0</param>
  if (info_.hardware_parameters.count("device") > 0) {
    port_name_ = info_.hardware_parameters["device"];
  } else {
    RCLCPP_FATAL(rclcpp::get_logger("Esp32Gripper"),
      "Parameter 'device' not defined in URDF!");
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_position_            = 0.0;
  hw_velocity_            = 0.0;
  hw_command_position_    = 0.174533;
  last_sent_command_      = -999.0;

  hw_cutter_position_     = 0.7;
  hw_cutter_velocity_     = 0.0;
  hw_cutter_command_      = 0.7;
  last_sent_cutter_command_ = -999.0;

  if (info_.joints.size() < 2) {
    RCLCPP_WARN(rclcpp::get_logger("Esp32Gripper"),
      "URDF has fewer than 2 joints. Cutter might not work.");
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32GripperHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 2. Open Serial Port
  try {
    serial_conn_.Open("/dev/ttyUSB_ESP32");
    serial_conn_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);

    // Set a short timeout for reads so we don't block the robot loop

  } catch (...) {
    RCLCPP_FATAL(rclcpp::get_logger("Esp32Gripper"),
      "Could not open serial port %s", port_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("Esp32Gripper"),
    "Connected to ESP32 on %s", port_name_.c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32GripperHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (serial_conn_.IsOpen()) {
    serial_conn_.Close();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Esp32GripperHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  // 1. Export GRIPPER State (Joint Index 0)
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_position_));
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &hw_velocity_));

  // 2. Export CUTTER State (Joint Index 1)
  if (info_.joints.size() >= 2) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[1].name, hardware_interface::HW_IF_POSITION, &hw_cutter_position_));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &hw_cutter_velocity_));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
Esp32GripperHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  // 1. Export GRIPPER Command (Joint Index 0)
  command_interfaces.emplace_back(hardware_interface::CommandInterface(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_command_position_));

  // 2. Export CUTTER Command (Joint Index 1)
  if (info_.joints.size() >= 2) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[1].name, hardware_interface::HW_IF_POSITION, &hw_cutter_command_));
  }

  return command_interfaces;
}

hardware_interface::return_type Esp32GripperHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Attempt to read from Serial
  if (serial_conn_.IsDataAvailable()) {
    std::string data;
    try {
      serial_conn_.ReadLine(data, '\n', 50);

      if (data.rfind("FB:", 0) == 0) {
        std::string values = data.substr(3);
        size_t comma = values.find(',');

        if (comma != std::string::npos) {
          double degrees    = std::stod(values.substr(0, comma));
          double cutter_val = std::stod(values.substr(comma + 1));

          double rads_from_hw = degrees * (M_PI / 180.0);

          // Precision Snapping
          if (std::abs(rads_from_hw - hw_command_position_) < 0.009) {
            hw_position_ = hw_command_position_;
          } else {
            hw_position_ = rads_from_hw;
          }

          if (cutter_val >= 0.6) {
            hw_cutter_position_ = 0.7;
          } else {
            hw_cutter_position_ = 0.0;
          }
        }
      }
    }
    catch (const LibSerial::ReadTimeout &) {
      RCLCPP_DEBUG(rclcpp::get_logger("Esp32Gripper"), "Serial read timed out.");
    }
    catch (const std::exception & e) {
      RCLCPP_ERROR(rclcpp::get_logger("Esp32Gripper"), "Serial Error: %s", e.what());
    }
  }  // End if DataAvailable

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Esp32GripperHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // --- 1. HANDLE GRIPPER (CMD:) ---
  if (std::abs(hw_command_position_ - last_sent_command_) > 0.001) {

    float target_degrees = hw_command_position_ * 57.29578f;

    if (target_degrees < 0)  target_degrees = 0;
    if (target_degrees > 95) target_degrees = 95;

    std::stringstream ss;
    ss << "CMD:" << std::fixed << std::setprecision(2) << target_degrees << "\n";

    try {
      serial_conn_.Write(ss.str());
      last_sent_command_ = hw_command_position_;
    } catch (...) {
      RCLCPP_ERROR(rclcpp::get_logger("Esp32Gripper"), "Serial Write Error: CMD");
    }
  }

  // --- 2. HANDLE CUTTER (CUT:) ---
  bool command_changed = std::abs(hw_cutter_command_ - last_sent_cutter_command_) > 0.05;

  if (command_changed) {
    // Logic: Only send "CUT:0.7" if we were previously "Open"   (< 0.1)
    // Logic: Only send "CUT:0.0" if we were previously "Closed" (> 0.6)
    bool should_send = false;

    if (hw_cutter_command_ >= 0.6 && last_sent_cutter_command_ <= 0.1) {
      should_send = true;  // Moving from Open to Closed
    } else if (hw_cutter_command_ <= 0.1 && last_sent_cutter_command_ >= 0.6) {
      should_send = true;  // Moving from Closed to Open
    }

    if (should_send) {
      std::stringstream ss;
      ss << "CUT:" << std::fixed << std::setprecision(1) << hw_cutter_command_ << "\n";

      try {
        serial_conn_.Write(ss.str());
        last_sent_cutter_command_ = hw_cutter_command_;
      } catch (...) {
        RCLCPP_ERROR(rclcpp::get_logger("Esp32Gripper"), "Serial Write Error: CUT");
      }
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace esp32_gripper_driver

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(esp32_gripper_driver::Esp32GripperHardware, hardware_interface::SystemInterface)