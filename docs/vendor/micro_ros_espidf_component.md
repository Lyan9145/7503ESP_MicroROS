# micro-ROS ESP-IDF component 来源

- 上游：https://github.com/micro-ROS/micro_ros_espidf_component
- 分支：`jazzy`
- 提交：`5cd71f525eedc1e59a48e3a12184ba75b60b05b7`
- IDF Component Manager 版本：`24.0.0`
- ROS package.xml 版本：`5.0.1`（上游 ROS 包与组件注册表使用不同版本编号）
- 引入日期：2026-10-05

源码直接纳入顶层仓库，保留上游 LICENSE、NOTICE 和第三方许可证。组件的 `.git` 已移出工程，供顶层 Git 统一管理。

应用资源覆盖放在根目录的 `app-colcon.meta`：`cmd_vel`、`servo_s1`、`servo_s2` 共 3 个订阅者。其余构建参数沿用上游 Jazzy `colcon.meta`。

`libmicroros.mk` 根据 Jazzy 分支生成 host 工具和 ESP32-S3 静态库；首次构建需要联网拉取依赖。依赖分支会移动，已验证构建的实际源码提交见 `micro_ros_sources.lock`。
