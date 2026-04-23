/**
 * 🛰️ UART COMMUNICATOR NODE
 * 
 * This is a standalone ROS 2 node that handles raw binary communication with 
 * microcontrollers using the custom Binary Serial protocol.
 * 
 * 🚀 HOW TO USE:
 * ros2 run motor_controller uart_communicator --ros-args -p device:=/dev/ttyACM0
 * 
 * 📝 TOPICS:
 * - Subscribes: /motor_command (std_msgs/msg/Float32) -> Target effort
 * - Publishes: /joint_states (sensor_msgs/msg/JointState) -> Telemetry
 */

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"

#include "motor_controller/serial_port.hpp"
#include "motor_controller/protocol.hpp"

using namespace std::chrono_literals;

class UartCommunicator : public rclcpp::Node
{
public:
  UartCommunicator()
  : Node("uart_communicator")
  {
    this->declare_parameter("device", "/dev/ttyACM0");
    this->declare_parameter("baud_rate", 115200);
    this->declare_parameter("loop_rate", 100);

    std::string device = this->get_parameter("device").as_string();
    int baud_rate = this->get_parameter("baud_rate").as_int();
    int loop_rate = this->get_parameter("loop_rate").as_int();

    try {
      RCLCPP_INFO(this->get_logger(), "Opening serial port: %s at %d baud", device.c_str(), baud_rate);
      serial_port_.open(device, baud_rate);
    } catch (const std::exception & e) {
      RCLCPP_FATAL(this->get_logger(), "Failed to open serial port: %s", e.what());
      rclcpp::shutdown();
      return;
    }

    state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    cmd_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "motor_command", 10, std::bind(&UartCommunicator::command_callback, this, std::placeholders::_1));

    auto period = std::chrono::milliseconds(1000 / loop_rate);
    timer_ = this->create_wall_timer(period, std::bind(&UartCommunicator::loop_callback, this));
  }

private:
  void command_callback(const std_msgs::msg::Float32::SharedPtr msg)
  {
    motor_controller::CommandPacket packet;
    packet.mode = static_cast<uint8_t>(motor_controller::ControlMode::TORQUE);
    packet.effort = msg->data;
    packet.position = 0.0f;
    packet.velocity = 0.0f;
    packet.crc = motor_controller::calculate_crc8(reinterpret_cast<uint8_t*>(&packet), sizeof(motor_controller::CommandPacket) - 1);

    if (serial_port_.is_open()) {
      serial_port_.write(reinterpret_cast<uint8_t*>(&packet), sizeof(motor_controller::CommandPacket));
    }
  }

  void loop_callback()
  {
    if (!serial_port_.is_open()) return;

    motor_controller::StatePacket packet;
    uint8_t buffer[sizeof(motor_controller::StatePacket)];
    bool packet_received = false;

    while (true) {
      uint8_t sync_byte;
      if (serial_port_.read(&sync_byte, 1) <= 0) break;

      if (sync_byte == 0xBB) {
        buffer[0] = sync_byte;
        ssize_t n = serial_port_.read(buffer + 1, sizeof(motor_controller::StatePacket) - 1);
        if (n == sizeof(motor_controller::StatePacket) - 1) {
          uint8_t calc_crc = motor_controller::calculate_crc8(buffer, sizeof(motor_controller::StatePacket) - 1);
          if (calc_crc == buffer[sizeof(motor_controller::StatePacket) - 1]) {
            memcpy(&packet, buffer, sizeof(motor_controller::StatePacket));
            packet_received = true;
          }
        }
      }
    }

    if (packet_received) {
      auto msg = sensor_msgs::msg::JointState();
      msg.header.stamp = this->get_clock()->now();
      msg.name.push_back("motor_1");
      msg.position.push_back(packet.position);
      msg.velocity.push_back(packet.velocity);
      msg.effort.push_back(packet.effort);
      state_pub_->publish(msg);
    }
  }

  motor_controller::SerialPort serial_port_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UartCommunicator>());
  rclcpp::shutdown();
  return 0;
}
