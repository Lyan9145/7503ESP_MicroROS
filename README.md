# ESP32-S3 micro-ROS 小车

固件使用 **ESP-IDF v5.5.5 + micro-ROS Jazzy**，通过 Wi-Fi/UDP 连接 Jazzy micro-ROS Agent。默认 ROS domain 为 `20`，Agent 端口为 `8090`。

## 编译

Linux（先安装 ESP-IDF v5.5.5；默认路径 `$HOME/esp-idf`）：

```bash
source "$HOME/esp-idf/export.sh"
idf.py --version  # ESP-IDF v5.5.5
python -m pip install catkin_pkg colcon-common-extensions lark 'empy<4' gnumake
./scripts/build_esp32s3.sh
```

如 IDF 安装在其他目录：`IDF_PATH=/path/to/esp-idf ./scripts/build_esp32s3.sh`。脚本自动清除已 source 的主机 ROS 2 路径，检查 IDF 版本，并在未配置目标时运行 `idf.py set-target esp32s3`。首次配置会联网生成 micro-ROS 静态库。

Windows PowerShell（同一会话中执行，构建工具需能运行组件的 GNU Make/POSIX shell 配方）：

```powershell
. "C:\Espressif\tools\Microsoft.v5.5.5.PowerShell_profile.ps1"
idf.py --version
python -m pip install "catkin_pkg" "colcon-common-extensions" "lark" "empy<4" "gnumake"
idf.py set-target esp32s3
idf.py build
```

固件位于 `build/main.bin`，引导程序位于 `build/bootloader/bootloader.bin`，分区表位于 `build/partition_table/partition-table.bin`。`idf.py set-target` 会重置本地 `sdkconfig`；目标已是 ESP32-S3 时直接运行 build。

## 网络和烧录

在已激活、已确认版本的 IDF 会话中执行 `idf.py menuconfig`，进入 `micro-ROS Settings` 设置 Wi-Fi SSID/密码及 Agent IP/端口，在应用设置中调整 domain 和 namespace。默认 IP `192.168.1.100` 是配置示例，需替换为实际 Agent 地址。网络凭据保存在不提交的 `sdkconfig` 中。

Windows 连接开发板后：

```powershell
idf.py -p COM7 -b 460800 flash
idf.py -p COM7 monitor
```

Linux 使用实际设备路径，例如 `idf.py -p /dev/ttyACM0 -b 460800 flash`。监视器用 `Ctrl+]` 退出。

Jazzy Agent（端口、domain 与固件一致）：

```bash
docker run --rm -it --net=host -e ROS_DOMAIN_ID=20 \
  microros/micro-ros-agent:jazzy udp4 --port 8090 -v6
```

## ROS 2 接口

| 方向 | 话题 | 消息 |
| --- | --- | --- |
| 订阅 | `cmd_vel` | `geometry_msgs/msg/Twist` |
| 订阅 | `servo_s1` | `std_msgs/msg/Int32` |
| 订阅 | `servo_s2` | `std_msgs/msg/Int32` |
| 发布 | `odom_raw` | `nav_msgs/msg/Odometry`，20 Hz |

`app-colcon.meta` 为 3 个订阅者分配资源；`sdkconfig.defaults` 固定 1000 Hz FreeRTOS tick（现有电机控制周期依赖此设置）、240 MHz CPU 和 4 MB flash。

主机键盘遥控包使用 ROS 2 Jazzy：

```bash
source /opt/ros/jazzy/setup.bash
cd src/car_ws
colcon build --packages-select keyboard_teleop
source install/setup.bash
ROS_DOMAIN_ID=20 ros2 run keyboard_teleop keyboard_node
```

## 版本管理

顶层 Git 仓库由 agent 管理，默认本地 `main` 分支；检查通过后提交相关源码、配置和文档。`sdkconfig`、`build/`、`managed_components/`、`.tools/`、ROS 2 和 micro-ROS 生成目录均不提交。IDF 组件版本由 `dependencies.lock` 固定，micro-ROS 组件来源见 [供应商记录](docs/vendor/micro_ros_espidf_component.md)，实际验证结果见 [迁移记录](docs/notes/2026-10-05-espidf-migration.md)。
