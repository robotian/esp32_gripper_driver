#ifndef ESP32_GRIPPER_HARDWARE_HPP_
#define ESP32_GRIPPER_HARDWARE_HPP_

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/rclcpp.hpp"

#include <libserial/SerialPort.h>
#include <vector>
#include <string>

namespace esp32_gripper_driver
{
class Esp32GripperHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Esp32GripperHardware);

  // Lifecycle methods
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  // Control loop methods
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Export interfaces
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

private:
  // Serial communication
  LibSerial::SerialPort serial_conn_;
  std::string port_name_;
  
  // Storage for ROS 2 Control
  double hw_position_ = 0.0;
  double hw_velocity_ = 0.0;
  double hw_command_position_ = 0.0;

  // Helper to keep track of commands
  double last_sent_command_ = -999.0;

  // --- JOINT 2: CUTTER (New) ---
  double hw_cutter_position_ = 0.4;
  double hw_cutter_velocity_ = 0.0;
  double hw_cutter_command_ = 0.4;
  double last_sent_cutter_command_ = -999.0;
  double actual_arduino_pos_ = 0.7; 
};
}  // namespace esp32_gripper_driver

#endif