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

Linux 连接开发板后：

```bash
idf.py -p /dev/ttyUSB0 -b 460800 flash
idf.py -p /dev/ttyUSB0 monitor
```

监视器用 `Ctrl+]` 退出。Windows 请将 `/dev/ttyUSB0` 替换为设备管理器中的实际 COM 端口。

Jazzy Agent（串口 transport，波特率 921600，与 `main/esp32_serial_transport.c` 一致；烧录前先停止 Agent 释放串口）：

```bash
docker run --rm -it --net=host --device=/dev/ttyUSB0 -e ROS_DOMAIN_ID=20 \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0 -b 921600 -v4
```

## ROS 2 接口

导航组使用说明（英文）：[ROS 2 接口文档](docs/ros_interface.md)，自定义消息字段见 [car_interfaces](src/car_ws/car_interfaces/README.md)。

| 方向 | 话题 | 消息 |
| --- | --- | --- |
| 订阅 | `cmd_vel` | `geometry_msgs/msg/Twist`；由估计器任务叠加航向修正后以 100 Hz 下发电机 |
| 订阅 | `servo_s1` | `std_msgs/msg/Int32` |
| 订阅 | `servo_s2` | `std_msgs/msg/Int32` |
| 订阅 | `slam_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped`，可选的激光 SLAM 位姿（见下文） |
| 订阅 | `heading_hold` | `std_msgs/msg/Bool`，航向保持开关，默认开启 |
| 发布 | `imu_raw` | `sensor_msgs/msg/Imu`，100 Hz；传感器坐标系 `imu_frame` 下的 `linear_acceleration`（m/s²）、`angular_velocity`（rad/s），不估计姿态（`orientation_covariance[0] = -1`） |
| 发布 | `wheel_odom` | `car_interfaces/msg/WheelOdom`，100 Hz；纯编码器航迹推算的位姿 x/y/yaw 与机体速度 vx/vy/wz |
| 发布 | `ekf_state` | `car_interfaces/msg/EkfState`，100 Hz；EKF 位姿、速度、陀螺/加速度计零偏、协方差对角线、静止标志、航向保持参考与修正量、SLAM 计数 |
| 发布 | `battery_state` | `sensor_msgs/msg/BatteryState`，1 Hz；`voltage` 为电池端电压（V，低通滤波） |
| 发布 | `motor_state` | `car_interfaces/msg/MotorState`，调试用，`debug.motor_hz` 非零时发布；每轮目标/实测速度、PWM 输出与前馈、电池电压、统一缩放比例 |
| 参数 | `/car_node` | ROS 2 参数服务（`ros2 param list/get/set/dump/load`），修改即时生效并在静止时写入 NVS flash，开机自动载入；见 [标定与参数](docs/calibration.md) |

所有发布者使用 best effort QoS（串口上不等待确认）；`ros2 topic echo/hz` 会自动匹配。时间戳取 IMU 采样时刻，启动时与 Agent 对时，之后每 10 s 只以最多 5 ms 的步长缓慢修正，保证时间戳单调（WSL2 主机墙钟有约 1 % 的抖动）。

921600 波特率约 90 KB/s，无法以 100 Hz 承载 `Imu` 加两个 `nav_msgs/Odometry`（约 728 B/条），因此编码器与 EKF 数据使用 `src/car_ws/car_interfaces` 中的紧凑消息（各约 50/110 B）。主机端需先构建该包才能解析：

```bash
source /opt/ros/jazzy/setup.bash
cd src/car_ws && colcon build --packages-select car_interfaces && source install/setup.bash
```

固件侧通过 `extra_ros_packages/car_interfaces`（指向 `src/car_ws/car_interfaces` 的符号链接）把该包编进 micro-ROS 静态库。修改消息或 `app-colcon.meta` 后需重新生成静态库：

```bash
cd extra_components/micro_ros_espidf_component
rm -rf libmicroros.a include micro_ros_src/build micro_ros_src/install micro_ros_src/log
cp -rfL ../../extra_ros_packages micro_ros_src/src/extra_packages/
cd ../.. && ./scripts/build_esp32s3.sh
```

### 标定与运行时参数

轮速前馈（每个电机）、电池电压补偿、麦轮运动学标定矩阵（前进/横移比例与交叉漂移）、加速度限幅、航向 PI 增益和陀螺比例因子都是 `/car_node` 的 ROS 2 参数，保存在 NVS（`params` 组件），开机在电机启动前载入。任一轮超过可达速度时四轮按同一比例缩小，保持运动方向。标定流程与脚本（`scripts/calib_wheels.py` 架空测电机、`scripts/calib_imu.py` 静止测 IMU、`scripts/calib_drive.py` 地面 2 m 实测求标定矩阵）见 [标定与参数](docs/calibration.md)。

### 估计器与航向保持

`components/estimator` 以 100 Hz 运行（核 1，优先级 9）：

- **EKF**（`ekf.c`，8 维状态：x、y、yaw、机体 vx/vy、陀螺 z 零偏、机体加速度计 x/y 零偏）。预测使用陀螺 z 和经杠杆臂补偿的机体加速度（IMU 位于 base_footprint 前后方向 x = −47 mm，补偿向心与切向加速度）；量测为编码器机体速度、静止时的零角速度（在线修正陀螺零偏）以及可选的 SLAM 位姿。轮子打滑时航向以陀螺为准。
- **启动标定**：上电后约 1 s 内静止平均陀螺得到初始零偏，并由重力方向校正 IMU 横滚/俯仰安装误差。**上电时请保持小车静止。** IMU 轴向经实测与车体 FLU 一致（z 朝上，左转陀螺 z 为正）。
- **航向保持**（`heading_ctrl.c`）：把 `cmd_vel.angular.z` 积分为参考航向，用 EKF 航向做 PI 反馈（kp 3.0、ki 0.8，修正量限幅 0.8 rad/s，误差超过 0.5 rad 时拖动参考防止积分饱和）。指令全零时释放。发布 `std_msgs/Bool false` 到 `heading_hold` 可关闭。
- **SLAM 输入**：`slam_pose` 的时间戳换算到 MCU 时间，结合 1.28 s 位姿历史把延迟量测补偿到当前时刻，再以 χ²（3 自由度 99.9 %）门限做更新。首次定位或连续 5 次被拒时视为坐标系切换，整体平移估计器与航向参考（不会让小车原地转向追随跳变）。之后 `ekf_state` 位于 SLAM 坐标系；若同时把 `ekf_state` 作为 SLAM 的里程计输入，会形成反馈回路，建议 SLAM 使用 `wheel_odom`。

测试工具：

```bash
./scripts/test_estimator_host.sh                     # 主机单元测试（无需 IDF）
python3 scripts/chassis_test.py rates 10             # 话题频率/时间戳
python3 scripts/chassis_test.py imu 2                # 静止 IMU 均值
python3 scripts/chassis_test.py drive 0.25 0 0 4 on  # 直行 1 m，航向保持开/关对比
```

实测结果见 [EKF 与航向保持记录](docs/notes/2026-11-02-ekf-heading-hold.md)。

电池采样使用 Yahboom [MicroROS-Board 电池电压教程](https://github.com/YahboomTechnology/MicroROS-Board/blob/main/02.%20ESP32%20basic%20course/05.%20Battery%20voltage%20detection.pdf) 的硬件参数：GPIO3（ADC1 channel 2）、12 dB 衰减，电池端电压按校准后的 ADC 引脚电压乘以 4.03 换算。

IMU 为板载 ICM-42670-P，I²C SDA=GPIO40、SCL=GPIO39、400 kHz，启动时探测 0x68/0x69 并校验 `WHO_AM_I=0x67`（本板实测地址见启动日志），配置为 ±4 g、±500 dps、400 Hz ODR、34 Hz 低通的低噪声模式，由估计器任务以 100 Hz 轮询读取。IMU 初始化失败时底盘照常运行，估计器退化为纯轮速里程计，不发布 `imu_raw`。

电机编号：M1 前左、M2 后左、M3 前右、M4 后右（`car_motion.c` 的正逆运动学共用 `Motion_Wheels_To_Body`）。

`app-colcon.meta` 为 5 个订阅者、4 个发布者分配资源；`sdkconfig.defaults` 固定 1000 Hz FreeRTOS tick（现有电机控制周期依赖此设置）、240 MHz CPU 和 4 MB flash。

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
