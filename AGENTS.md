# ESP-IDF 工作说明

本项目目标芯片为 `esp32s3`，使用 ESP-IDF `v5.5.5` 和 micro-ROS Jazzy。
后续 agent 在执行任何构建、配置或烧录前，必须在执行这些命令的同一个 shell 会话中激活环境并确认 `idf.py --version` 输出为 `ESP-IDF v5.5.5`。

Windows PowerShell：

```powershell
. "C:\Espressif\tools\Microsoft.v5.5.5.PowerShell_profile.ps1"
idf.py --version
```

Linux Bash（本机 IDF 路径为 `/home/lyan/esp-idf`，其他机器按实际路径修改）：

```bash
source /home/lyan/esp-idf/export.sh
idf.py --version
```

构建环境应清除已 source 的主机 ROS 2 路径，避免交叉编译误用主机库。Linux 优先使用 `./scripts/build_esp32s3.sh`，该脚本会清理环境、激活 IDF 并核对版本。

工程内的 `extra_components/micro_ros_espidf_component` 是官方 Jazzy 组件（24.x），来源见 `docs/vendor/micro_ros_espidf_component.md`；首次构建前，如果 IDF Python 虚拟环境缺少依赖，执行：

```powershell
python -m pip install "catkin_pkg" "colcon-common-extensions" "lark" "empy<4" "gnumake"
```

构建命令（始终使用已激活的同一个会话；目标已是 `esp32s3` 时直接 build，`set-target` 会重置本地 sdkconfig）：

```powershell
idf.py set-target esp32s3
idf.py build
```

Linux Bash 连接开发板后使用 `/dev/ttyUSB0` 烧录：

```bash
idf.py -p /dev/ttyUSB0 -b 460800 flash
```

如果串口被占用，先关闭串口监视器或其他占用 `/dev/ttyUSB0` 的程序。需要查看启动日志时使用 `idf.py -p /dev/ttyUSB0 monitor`，退出监视器使用 `Ctrl+]`。清理重新生成时使用 `idf.py fullclean`，不要提交 `build/`、`src/car_ws/build/`、`src/car_ws/install/` 或 `src/car_ws/log/`。

项目使用顶层 Git 仓库和 `main` 分支，由 agent 管理源码、配置和文档。每次任务先检查 `git status`，保留用户已有改动；在相关检查通过后提交本次任务修改，并在回复中报告提交哈希和验证结果。未配置远程仓库时只做本地提交；不要自行创建远程仓库或推送。

提交 `sdkconfig.defaults`、`app-colcon.meta`、`dependencies.lock` 和供应商组件源码；不要提交含 Wi-Fi 密码的本地 `sdkconfig`、`.tools/`、`managed_components/` 或 micro-ROS 的生成文件/工作区。不要把组件目录的嵌套 Git 元数据重新加入项目。订阅者/发布者的资源数量（当前 5/4）在项目级 `app-colcon.meta` 中配置，避免修改上游组件默认值。更新上游组件时记录分支、提交哈希和本地补丁。
