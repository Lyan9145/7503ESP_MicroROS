#pragma once

#include <stdbool.h>

#include <rclc/executor.h>
#include <rclc_parameter/rclc_parameter.h>

// ROS 2 参数服务：把 params 组件的参数表暴露为 /car_node 的参数。
// ROS 2 parameter server exposing the params component table as /car_node parameters.
//
//   ros2 param list /car_node
//   ros2 param set /car_node kin.scale_x 1.012      # doubles need a decimal point
//   ros2 param set /car_node params.reset true      # defaults + erase flash
//
// Accepted changes take effect immediately and are written to NVS once the robot has not
// been driven for PARAM_SAVE_DELAY_MS (flash writes stall both cores for a few ms).

// Executor handles used by the parameter server
#define PARAM_SERVER_HANDLES RCLC_EXECUTOR_PARAMETER_SERVER_HANDLES

// from_nvs: whether the stored set was loaded at boot (shown as read-only params.from_nvs).
bool Param_Server_Init(rcl_node_t *node, rclc_executor_t *executor, bool from_nvs);

// Call periodically from the micro-ROS task: performs deferred saves and resets.
void Param_Server_Spin(void);
