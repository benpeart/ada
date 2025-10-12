#include "globals.h"
#include "debug.h"
#include "cmd_vel_subscriber.h"

#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>

// RCL objects
static rcl_node_t node;
static rcl_allocator_t allocator;
static rclc_support_t support;
static rclc_executor_t executor;
static rcl_subscription_t subscriber;

// Message
geometry_msgs__msg__Twist cmd_vel_msg;

// Error handling macros
#define RCCHECK(fn)                                                                                        \
    {                                                                                                      \
        rcl_ret_t temp_rc = fn;                                                                            \
        if ((temp_rc != RCL_RET_OK))                                                                       \
        {                                                                                                  \
            DB_PRINTF("Call failed on line %d: %s returned %d. Aborting.\n", __LINE__, #fn, (int)temp_rc); \
            return temp_rc;                                                                                \
        }                                                                                                  \
    }
#define RCSOFTCHECK(fn)                                                                                      \
    {                                                                                                        \
        rcl_ret_t temp_rc = fn;                                                                              \
        if ((temp_rc != RCL_RET_OK))                                                                         \
        {                                                                                                    \
            DB_PRINTF("Call failed on line %d: %s returned %d. Continuing.\n", __LINE__, #fn, (int)temp_rc); \
        }                                                                                                    \
    }

extern remoteControlType remoteControl;

// Callback function for cmd_vel messages - converts to differential drive commands
/*
    Test with

    # Move forward at 0.5 m/s
    ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

    # Turn in place at 1 rad/s
    ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.0}}"

    # Move forward while turning
    ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"

    # Reverse
    ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"

    # Stop
    ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
*/
void cmd_vel_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;

    // Extract velocities from cmd_vel message
    float linear_x = msg->linear.x;   // m/s forward/backward
    float angular_z = msg->angular.z; // rad/s rotation (positive = counter-clockwise)

    // Scale factors to convert from m/s and rad/s to remoteControl units (-100 to +100)
    float linear_scale = 20.0;  // Adjust based on your robot's max speed
    float angular_scale = 30.0; // Adjust based on your robot's turning rate
    
    // Convert to remoteControl format
    // speed: positive = forward, negative = backward
    // steer: positive = turn right, negative = turn left
    remoteControl.speed = linear_x * linear_scale;
    remoteControl.steer = angular_z * angular_scale;
    
    // Clamp values to valid range (-100 to +100)
    remoteControl.speed = constrain(remoteControl.speed, -100.0f, 100.0f);
    remoteControl.steer = constrain(remoteControl.steer, -100.0f, 100.0f);

    DB_PRINTF("cmd_vel: linear=%.3f angular=%.3f -> speed=%.1f steer=%.1f\n",
              linear_x, angular_z, remoteControl.speed, remoteControl.steer);
}

rcl_ret_t cmd_vel_setup()
{
    // set_microros_wifi_transports(NULL, NULL, "192.168.1.198", 8888);
    DB_PRINTLN("cmd_vel_setup: Configuring WiFi transport");
    static struct micro_ros_agent_locator locator;
    locator.address.fromString("192.168.1.198");
    locator.port = 8888;
    rmw_uros_set_custom_transport(
        false,
        (void *)&locator,
        arduino_wifi_transport_open,
        arduino_wifi_transport_close,
        arduino_wifi_transport_write,
        arduino_wifi_transport_read);
    delay(2000); // Critical delay

    // Initialize micro-ROS allocator
    allocator = rcl_get_default_allocator();

    // Initialize rclc support structure with custom allocator
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

    // Create node object
    RCCHECK(rclc_node_init_default(&node, "cmd_vel_subscriber_node", "", &support));

    // Initialize subscriber
    RCCHECK(rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel"));

    // Initialize executor
    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &cmd_vel_msg, cmd_vel_callback, ON_NEW_DATA));

    DB_PRINTLN("micro_ros cmd_vel subscriber initialized successfully!");

    return RCL_RET_OK;
}

rcl_ret_t cmd_vel_loop()
{
    // Spin the executor to process incoming messages
    RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));

    return RCL_RET_OK;
}

rcl_ret_t cmd_vel_destroy()
{
    // Clean up
    RCCHECK(rcl_subscription_fini(&subscriber, &node));
    RCCHECK(rcl_node_fini(&node));
    RCCHECK(rclc_support_fini(&support));

    return RCL_RET_OK;
}
