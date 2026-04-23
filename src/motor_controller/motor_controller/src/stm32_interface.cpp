/**
 * ⚙️ STM32 HARDWARE INTERFACE (ros2_control)
 * 
 * This plugin implements the hardware interface for STM32-based actuators.
 * It is designed to be loaded by the 'controller_manager'.
 * 
 * 🚀 HOW TO USE:
 * Refer to 'motor.launch.py' for integration details.
 */

#include "motor_controller/stm32_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace motor_controller
{
Stm32Interface::Stm32Interface()
: current_mode_(ControlMode::NONE)
{
}

Stm32Interface::~Stm32Interface()
{
  on_deactivate(rclcpp_lifecycle::State());
}

CallbackReturn Stm32Interface::on_init(const hardware_interface::HardwareInfo & info)
{
  info_ = info;

  // Get parameters
  device_ = info_.hardware_parameters["device"];
  baud_rate_ = std::stoi(info_.hardware_parameters["baud_rate"]);

  hw_commands_pos_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_vel_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_eff_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  
  hw_states_pos_.resize(info_.joints.size(), 0.0);
  hw_states_vel_.resize(info_.joints.size(), 0.0);
  hw_states_eff_.resize(info_.joints.size(), 0.0);

  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    if (joint.command_interfaces.size() < 1) {
       RCLCPP_ERROR(rclcpp::get_logger("Stm32Interface"), "Joint '%s' has no command interfaces.", joint.name.c_str());
       return CallbackReturn::ERROR;
    }
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Stm32Interface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_pos_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_vel_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_states_eff_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> Stm32Interface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_pos_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_vel_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_commands_eff_[i]));
  }

  return command_interfaces;
}

CallbackReturn Stm32Interface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("Stm32Interface"), "Activating STM32 Interface...");
  try {
    serial_port_.open(device_, baud_rate_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("Stm32Interface"), "Failed to open serial port: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Stm32Interface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("Stm32Interface"), "Deactivating STM32 Interface...");
  serial_port_.close();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type Stm32Interface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!serial_port_.is_open()) return hardware_interface::return_type::ERROR;

  StatePacket packet;
  uint8_t buffer[sizeof(StatePacket)];
  bool packet_received = false;

  // Drain the buffer to get the LATEST packet (crucial for 1kHz)
  while (true) {
    uint8_t sync_byte;
    if (serial_port_.read(&sync_byte, 1) <= 0) break;

    if (sync_byte == 0xBB) {
      buffer[0] = sync_byte;
      ssize_t n = serial_port_.read(buffer + 1, sizeof(StatePacket) - 1);
      if (n == sizeof(StatePacket) - 1) {
        uint8_t calc_crc = calculate_crc8(buffer, sizeof(StatePacket) - 1);
        if (calc_crc == buffer[sizeof(StatePacket) - 1]) {
          memcpy(&packet, buffer, sizeof(StatePacket));
          packet_received = true;
        }
      }
    }
  }

  if (packet_received) {
    // Assuming 1 joint for the binary packet. 
    // For multiple joints, the packet structure should be expanded.
    hw_states_pos_[0] = packet.position;
    hw_states_vel_[0] = packet.velocity;
    hw_states_eff_[0] = packet.effort;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Stm32Interface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!serial_port_.is_open()) return hardware_interface::return_type::ERROR;

  CommandPacket packet;
  packet.start_byte = 0xAA;

  // Determine mode based on command availability
  if (!std::isnan(hw_commands_pos_[0])) {
    packet.mode = static_cast<uint8_t>(ControlMode::POSITION);
    packet.position = static_cast<float>(hw_commands_pos_[0]);
    packet.velocity = 0.0f;
    packet.effort = 0.0f;
  } else if (!std::isnan(hw_commands_vel_[0])) {
    packet.mode = static_cast<uint8_t>(ControlMode::VELOCITY);
    packet.velocity = static_cast<float>(hw_commands_vel_[0]);
    packet.position = 0.0f;
    packet.effort = 0.0f;
  } else if (!std::isnan(hw_commands_eff_[0])) {
    packet.mode = static_cast<uint8_t>(ControlMode::TORQUE);
    packet.effort = static_cast<float>(hw_commands_eff_[0]);
    packet.position = 0.0f;
    packet.velocity = 0.0f;
  } else {
    packet.mode = static_cast<uint8_t>(ControlMode::NONE);
    packet.position = 0.0f;
    packet.velocity = 0.0f;
    packet.effort = 0.0f;
  }

  packet.crc = calculate_crc8(reinterpret_cast<uint8_t*>(&packet), sizeof(CommandPacket) - 1);
  serial_port_.write(reinterpret_cast<uint8_t*>(&packet), sizeof(CommandPacket));

  return hardware_interface::return_type::OK;
}

}  // namespace motor_controller

PLUGINLIB_EXPORT_CLASS(motor_controller::Stm32Interface, hardware_interface::SystemInterface)
