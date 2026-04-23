/**
 * 🛰️ MICRO-ROS COMMUNICATOR NODE
 * 
 * This node acts as a bridge/monitor for the micro-ROS node running on the MCU.
 * It ensures the high-level ROS 2 system can talk to the microcontroller node.
 * 
 * 🚀 HOW TO USE:
 * 1. Run the micro-ros-agent (Docker/Native).
 * 2. Run this node: 'ros2 run motor_controller micro_ros_communicator'
 * 
 * 📝 TOPICS:
 * - Subscribes: /joint_states (sensor_msgs/msg/JointState) from MCU
 * - Publishes: /motor_command (std_msgs/msg/Float32) to MCU
 */

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace std::chrono_literals;

class MicroRosCommunicator : public rclcpp::Node
{
public:
  MicroRosCommunicator()
  : Node("micro_ros_communicator")
  {
    // Subscriber to micro-ROS state
    state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, std::bind(&MicroRosCommunicator::state_callback, this, std::placeholders::_1));

    // Publisher to micro-ROS command
    cmd_pub_ = this->create_publisher<std_msgs::msg::Float32>("motor_command", 10);

    // Timer for sending periodic heartbeat or test commands
    timer_ = this->create_wall_timer(
      500ms, std::bind(&MicroRosCommunicator::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Micro-ROS Communicator Node Started");
  }

private:
  void state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (msg->name.empty()) return;
    
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "Received State from MCU: [%s] Pos: %.2f, Vel: %.2f",
      msg->name[0].c_str(), msg->position[0], msg->velocity[0]);
  }

  void timer_callback()
  {
    // Example: Sending a sine wave command to test the motor
    auto msg = std_msgs::msg::Float32();
    msg.data = sin(this->get_clock()->now().seconds());
    cmd_pub_->publish(msg);
  }

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MicroRosCommunicator>());
  rclcpp::shutdown();
  return 0;
}
