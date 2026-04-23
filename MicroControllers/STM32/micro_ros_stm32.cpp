/**
 * 🛠️ STM32 MICRO-ROS FIRMWARE (NATIVE ROS 2)
 * 
 * TARGET: STM32 with Micro-ROS Support
 * PROTOCOL: XRCE-DDS over Serial/UDP
 * 
 * 🚀 HOW TO USE:
 * 1. Setup the micro-ROS build system for STM32 (https://micro.ros.org).
 * 2. Ensure the 'rclc' and 'sensor_msgs' libraries are linked.
 * 3. Start the micro-ROS agent on your PC: 
 *    'docker run -it --rm --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyACM0'
 * 4. The node 'stm32_motor_node' will appear in 'ros2 node list'.
 */

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/float32.h>

#include <stdio.h>
#include <unistd.h>
#include <time.h>

/**
 * Micro-ROS Firmware for STM32 Motor Control
 * 
 * This example demonstrates:
 * 1. Publishing /joint_states at 100Hz (can be tuned to 1kHz)
 * 2. Subscribing to /motor_command
 * 3. Handling micro-ROS lifecycle and executor
 */

// --- MICRO-ROS GLOBALS ---
rcl_publisher_t publisher;
rcl_subscription_t subscriber;
sensor_msgs__msg__JointState msg_joint_state;
std_msgs__msg__Float32 msg_command;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// --- MOCK HARDWARE STATE ---
float current_position = 0.0;
float current_velocity = 0.0;
float target_effort = 0.0;

// --- ERROR HANDLING ---
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Aborting.\n",__LINE__,(int)temp_rc); return;}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){printf("Failed status on line %d: %d. Continuing.\n",__LINE__,(int)temp_rc);}}

// --- SUBSCRIPTION CALLBACK ---
void subscription_callback(const void * msgin) {
  const std_msgs__msg__Float32 * msg = (const std_msgs__msg__Float32 *)msgin;
  target_effort = msg->data;
  // Apply control to hardware here
}

// --- TIMER CALLBACK (100Hz for telemetry) ---
void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (timer != NULL) {
    // Update message data from hardware sensors
    msg_joint_state.position.data[0] = current_position;
    msg_joint_state.velocity.data[0] = current_velocity;
    msg_joint_state.effort.data[0] = target_effort;
    
    // Fill timestamp
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    msg_joint_state.header.stamp.sec = ts.tv_sec;
    msg_joint_state.header.stamp.nanosec = ts.tv_nsec;

    RCSOFTCHECK(rcl_publish(&publisher, &msg_joint_state, NULL));
  }
}

void setup() {
  allocator = rcl_get_default_allocator();

  // Initialize micro-ROS support
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // Create node
  RCCHECK(rclc_node_init_default(&node, "stm32_motor_node", "", &support));

  // Create publisher
  RCCHECK(rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "joint_states"));

  // Create subscriber
  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "motor_command"));

  // Create timer
  const unsigned int timer_timeout = 10; // 100Hz
  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(timer_timeout),
    timer_callback));

  // Create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &msg_command, &subscription_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  // Initialize message memory (important for micro-ROS)
  static char joint_name[] = "motor_1";
  msg_joint_state.name.data = (rosidl_runtime_c__String*) malloc(sizeof(rosidl_runtime_c__String));
  msg_joint_state.name.size = 1;
  msg_joint_state.name.capacity = 1;
  msg_joint_state.name.data[0].data = joint_name;
  msg_joint_state.name.data[0].size = strlen(joint_name);
  
  msg_joint_state.position.data = (double*) malloc(sizeof(double));
  msg_joint_state.position.size = 1;
  msg_joint_state.position.capacity = 1;
  
  msg_joint_state.velocity.data = (double*) malloc(sizeof(double));
  msg_joint_state.velocity.size = 1;
  msg_joint_state.velocity.capacity = 1;

  msg_joint_state.effort.data = (double*) malloc(sizeof(double));
  msg_joint_state.effort.size = 1;
  msg_joint_state.effort.capacity = 1;
}

void loop() {
  // Executor handles both timer and subscription callbacks
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
}

int main() {
  // System init (HAL_Init, clock config, etc.)
  // MX_USART_Init(); 
  
  setup();
  while(1) {
    loop();
    
    // In a real STM32 app, you'd also have a high-priority 1kHz timer interrupt
    // for the PID loop, while micro-ROS runs in the main loop or a lower priority task.
    current_position += current_velocity * 0.001; // Mock integration
  }
  return 0;
}
