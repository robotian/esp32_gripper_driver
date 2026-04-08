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
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 1. Read parameters from URDF
  // We expect: <param name="device">/dev/ttyUSB0</param>
  if (info_.hardware_parameters.count("device") > 0) {
      port_name_ = info_.hardware_parameters["device"];
  } else {
      RCLCPP_FATAL(rclcpp::get_logger("Esp32Gripper"), "Parameter 'device' not defined in URDF!");
      return hardware_interface::CallbackReturn::ERROR;
  }

  hw_gripper_position_ = 0.0;
  hw_gripper_velocity_ = 0.0;
  hw_gripper_command_ = 0.0;
  last_sent_command_ = -999.0;

  hw_cutter_position_ = 0.0;
  hw_cutter_velocity_ = 0.0;
  hw_cutter_command_ = 0.0;
  last_sent_cutter_command_ = -999.0;

  if (info_.joints.size() < 2) {
    RCLCPP_WARN(rclcpp::get_logger("Esp32Gripper"), "URDF has fewer than 2 joints. Cutter might not work.");
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32GripperHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // 2. Open Serial Port
  try {
    serial_conn_.Open(port_name_);
    serial_conn_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);

    
    // Set a short timeout for reads so we don't block the robot loop

  } catch (...) {
    RCLCPP_FATAL(rclcpp::get_logger("Esp32Gripper"), "Could not open serial port %s", port_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("Esp32Gripper"), "Connected to ESP32 on %s", port_name_.c_str());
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
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_gripper_position_));
  state_interfaces.emplace_back(hardware_interface::StateInterface(
    info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &hw_gripper_velocity_));

// // 2. Export CUTTER State (Joint Index 1)
  if (info_.joints.size() >= 2) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[1].name, hardware_interface::HW_IF_POSITION, &hw_cutter_position_));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &hw_cutter_velocity_));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> Esp32GripperHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  command_interfaces.emplace_back(hardware_interface::CommandInterface(
    info_.joints[0].name, hardware_interface::HW_IF_POSITION, &hw_gripper_command_));
   if (info_.joints.size() >= 2) {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
         info_.joints[1].name, hardware_interface::HW_IF_POSITION, &hw_cutter_command_));
  }
  return command_interfaces;
}
hardware_interface::return_type Esp32GripperHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!serial_conn_.IsOpen()) {
    return hardware_interface::return_type::OK;
  }

  if (serial_conn_.IsDataAvailable()) {
    std::string data;
    try {
      // Read until newline, but with a short timeout (e.g., 50ms)
      serial_conn_.ReadLine(data, '\n', 50);
      
      if (data.rfind("FB:", 0) == 0) {
        std::string values = data.substr(3);
        size_t comma = values.find(',');
        if (comma != std::string::npos) {
          hw_cutter_position_ = std::stod(values.substr(0, comma));
          // Convert incoming degrees to radians for ROS
          double degrees = std::stod(values.substr(comma + 1));
          hw_gripper_position_ = degrees * (M_PI / 180.0);
        }
      }
    } 
    catch (const LibSerial::ReadTimeout&) {
      // We catch the timeout so the node doesn't crash!
      RCLCPP_DEBUG(rclcpp::get_logger("Esp32Gripper"), "Serial read timed out.");
    }
    catch (const std::exception& e) {
      RCLCPP_ERROR(rclcpp::get_logger("Esp32Gripper"), "Serial Error: %s", e.what());
    }
  }
  return hardware_interface::return_type::OK;
}
hardware_interface::return_type Esp32GripperHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // 1. Servo (Gripper) - Joint 0
  if (std::abs(hw_gripper_command_ - last_sent_command_) > 0.01) {
    double degrees = hw_gripper_command_ * (180.0 / M_PI);
    int gripper_val = static_cast<int>(degrees);// we convert to Int to send to ESP32
    std::string cmd = std::to_string(gripper_val) + "\n";
    serial_conn_.Write(cmd);
    last_sent_command_ = hw_gripper_command_;

  }

  // 2. Relay (Cutter) - Joint 1
  if (info_.joints.size() >= 2) {
    if (std::abs(hw_cutter_command_ - last_sent_cutter_command_) > 0.0001) {
      std::string cutter_val = (hw_cutter_command_ > 0.001) ? "0.005" : "0.0";
      std::string cmd = "CUT:" + cutter_val + "\n";
      serial_conn_.Write(cmd);
      last_sent_cutter_command_ = hw_cutter_command_;
    }
  }
  return hardware_interface::return_type::OK;
}

} // namespace esp32_gripper_driver

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(esp32_gripper_driver::Esp32GripperHardware, hardware_interface::SystemInterface)