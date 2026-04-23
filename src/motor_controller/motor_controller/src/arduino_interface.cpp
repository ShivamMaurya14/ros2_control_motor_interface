/**
 * ⚙️ ARDUINO HARDWARE INTERFACE (ros2_control)
 * 
 * This plugin implements the hardware interface for Arduino-based mobile robots.
 * It supports dual motor control using the Binary Serial protocol.
 * 
 * 🚀 HOW TO USE:
 * Ensure your URDF specifies 'arduino_controller/ArduinoInterface' as the hardware plugin.
 */

#include "motor_controller/arduino_interface.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <iostream>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include <string>
#include <cmath>
#include <std_msgs/msg/float32.hpp>

namespace arduino_controller
{
ArduinoInterface::ArduinoInterface() 
{
}

ArduinoInterface::~ArduinoInterface()
{
  on_deactivate(rclcpp_lifecycle::State());
}

CallbackReturn ArduinoInterface::on_init(const hardware_interface::HardwareInfo & hardware_info)
{
  info_ = hardware_info;

  node_ = std::make_shared<rclcpp::Node>("velocity_publisher_node");
  publisher_ = node_->create_publisher<std_msgs::msg::Float32>("w_velocity", 10);

  velocity_commands_.resize(info_.joints.size(), 0.0);
  prev_velocity_commands_.resize(info_.joints.size(), 0.0);
  velocity_states_.resize(info_.joints.size(), 0.0);
  position_states_.resize(info_.joints.size(), 0.0);

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArduinoInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_states_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_states_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ArduinoInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_commands_[i]));
  }
  return command_interfaces;
}

CallbackReturn ArduinoInterface::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ArduinoInterface"), "Activating Arduino Interface...");
  try {
    serial_port_.open("/dev/ttyACM0", 115200);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("ArduinoInterface"), "Failed to open serial port: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArduinoInterface::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  serial_port_.close();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type ArduinoInterface::read(const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!serial_port_.is_open()) return hardware_interface::return_type::OK;

  motor_controller::DualStatePacket packet;
  uint8_t buffer[sizeof(motor_controller::DualStatePacket)];
  bool packet_received = false;

  while (true) {
    uint8_t sync;
    if (serial_port_.read(&sync, 1) <= 0) break;

    if (sync == 0xBB) {
      buffer[0] = sync;
      ssize_t n = serial_port_.read(buffer + 1, sizeof(motor_controller::DualStatePacket) - 1);
      if (n == sizeof(motor_controller::DualStatePacket) - 1) {
        uint8_t calc_crc = motor_controller::calculate_crc8(buffer, sizeof(motor_controller::DualStatePacket) - 1);
        if (calc_crc == buffer[sizeof(motor_controller::DualStatePacket) - 1]) {
          memcpy(&packet, buffer, sizeof(motor_controller::DualStatePacket));
          packet_received = true;
        }
      }
    }
  }

  double dt = period.seconds();
  if (packet_received) {
    velocity_states_[0] = packet.velocity1 * (2 * M_PI / 60.0);
    velocity_states_[1] = packet.velocity2 * (2 * M_PI / 60.0);
  }

  for (size_t i = 0; i < info_.joints.size(); ++i)
  {
    double delta_position = velocity_states_[i] * dt;
    position_states_[i] += delta_position;
    while (position_states_[i] > M_PI) position_states_[i] -= 2 * M_PI;
    while (position_states_[i] < -M_PI) position_states_[i] += 2 * M_PI;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArduinoInterface::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/) {
  if (!serial_port_.is_open()) return hardware_interface::return_type::OK;

  motor_controller::DualCommandPacket packet;
  packet.start_byte = 0xAA;
  packet.mode = 1;
  packet.velocity1 = static_cast<float>(velocity_commands_.at(0));
  packet.velocity2 = static_cast<float>(velocity_commands_.at(1));
  packet.crc = motor_controller::calculate_crc8(reinterpret_cast<uint8_t*>(&packet), sizeof(motor_controller::DualCommandPacket) - 1);

  serial_port_.write(reinterpret_cast<uint8_t*>(&packet), sizeof(motor_controller::DualCommandPacket));
  return hardware_interface::return_type::OK;
}

}  // namespace arduino_controller

PLUGINLIB_EXPORT_CLASS(arduino_controller::ArduinoInterface, hardware_interface::SystemInterface)
