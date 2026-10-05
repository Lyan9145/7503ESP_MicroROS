# ESP-IDF 5.5.5 + micro-ROS Jazzy 迁移记录

- 原 `build/` 来自 Linux 路径 `/home/hopper/...` 和 ESP-IDF v5.1.2，已判定为不可复用的生成物。
- 工程的 `CMakeLists.txt` 原来引用项目外的 `../../extra_components`；改为仓库内 `extra_components/`，并放入官方 micro-ROS Jazzy 组件，使构建不依赖外部绝对路径。
- `extra_components/micro_ros_espidf_component` 使用官方 `jazzy` 分支（组件版本 24.x），其 `libmicroros.mk` 固定拉取 Jazzy 对应的 ROS 2 / micro-ROS 源码分支。
- 目标保持为 ESP32-S3，Linux 烧录串口按当前设备枚举为 `/dev/ttyUSB0`。
- IDF 5.5.5 的 Python 虚拟环境需要 `catkin_pkg`、`colcon-common-extensions`、`lark`、`empy<4` 和 `gnumake` 才能生成 micro-ROS 静态库。

## 本机验证

- ESP-IDF：`ESP-IDF v5.5.5`
- 目标：`esp32s3`
- ROS 2：Jazzy（主机环境 `/opt/ros/jazzy`）
- 构建命令：`idf.py set-target esp32s3`、`idf.py build`

构建结果（2026-10-05）：ESP-IDF v5.5.5 的 `esp32s3` 固件成功完成，micro-ROS Jazzy 主机/交叉编译共 74 个包成功；`build/main.bin` 为 0xDA7D0 字节，1 MiB 应用分区剩余 15%。

micro-ROS 依赖源码的实际提交记录在 `docs/vendor/micro_ros_sources.lock`；这些目录只是构建缓存，不提交到仓库。
