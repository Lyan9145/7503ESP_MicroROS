# micro-ROS ESP-IDF component 来源

- 上游：https://github.com/micro-ROS/micro_ros_espidf_component
- 分支：`jazzy`
- 提交：`5cd71f525eedc1e59a48e3a12184ba75b60b05b7`
- IDF Component Manager 版本：`24.0.0`
- ROS package.xml 版本：`5.0.1`（上游 ROS 包与组件注册表使用不同版本编号）
- 引入日期：2026-10-05

源码直接纳入顶层仓库，保留上游 LICENSE、NOTICE 和第三方许可证。组件的 `.git` 已移出工程，供顶层 Git 统一管理。

应用资源覆盖放在根目录的 `app-colcon.meta`：`cmd_vel`、`servo_s1`、`servo_s2`、`slam_pose`、`heading_hold` 共 5 个订阅者，`imu_raw`、`wheel_odom`、`ekf_state`、`battery_state` 共 4 个发布者。其余构建参数沿用上游 Jazzy `colcon.meta`。

自定义消息包 `car_interfaces` 通过组件支持的项目级 `extra_ros_packages/` 目录加入构建（符号链接到 `src/car_ws/car_interfaces`），无需修改上游组件。

当前应用使用 UART0 串口 transport。根目录 `app-colcon.meta` 覆盖上游的 UDP 默认值，启用 custom stream framing 并关闭 discovery、UDP、TCP；UART transport 实现在 `main/esp32_serial_transport.c`，与 `/dev/ttyUSB0` 的 CP2102 连接使用 921600 8N1（115200 无法承载 odom、电池和 IMU 三个 20 Hz 话题，实测各约 6 Hz）。Agent 需使用 `micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600`。

`libmicroros.mk` 根据 Jazzy 分支生成 host 工具和 ESP32-S3 静态库；首次构建需要联网拉取依赖。依赖分支会移动，已验证构建的实际源码提交见 `micro_ros_sources.lock`。
