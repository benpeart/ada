#ifndef CMD_VEL_SUBSCRIBER_H
#define CMD_VEL_SUBSCRIBER_H

#include <rclc/executor.h>

rcl_ret_t cmd_vel_setup();
rcl_ret_t cmd_vel_loop();
rcl_ret_t cmd_vel_destroy();

#endif // CMD_VEL_SUBSCRIBER_H