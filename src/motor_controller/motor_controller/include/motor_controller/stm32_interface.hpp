#ifndef MOTOR_CONTROLLER__STM32_INTERFACE_HPP_
#define MOTOR_CONTROLLER__STM32_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

#include "motor_controller/protocol.hpp"
#include "motor_controller/serial_port.hpp"

namespace motor_controller
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class Stm32Interface : public hardware_interface::SystemInterface
{
public:
  Stm32Interface();
  virtual ~Stm32Interface();

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  SerialPort serial_port_;
  std::string device_;
  int baud_rate_;

  // Commands
  std::vector<double> hw_commands_pos_;
  std::vector<double> hw_commands_vel_;
  std::vector<double> hw_commands_eff_;

  // States
  std::vector<double> hw_states_pos_;
  std::vector<double> hw_states_vel_;
  std::vector<double> hw_states_eff_;

  // Control mode
  ControlMode current_mode_;
};

}  // namespace motor_controller

#endif  // MOTOR_CONTROLLER__STM32_INTERFACE_HPP_
