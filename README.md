# sentry_nav_071

面向 RoboMaster 的 Livox MID-360 建图、重定位与全向底盘导航工作区，从 MiniPC 的 `nav_ws_IOT` 源码整理而来。

**下位机每发一个编号，只执行一个目标。** `0` 回建图起点，`1` 去地图中心，`2` 去指定坐标，`-1` 取消。串口使用文本数字加换行。改点位看 [第 9 节](#9-实车导航与编号指令)，改车体半径、窄通道、刹车和重定位看 [第 13 节](#13-参数与环境变量)。首次使用先人工建图并保存 PGM/YAML/PCD，再启动仿真或实车导航。

**目录已按功能重排**　从 [代码索引](#151-主要文件) 查找对应模块。三个入口仍为 `./lqy_mapping.sh`、`./lqy_navigation.sh` 和 `./lqy_simulation.sh`。旧工作区和已部署的 systemd 服务请先查看 [迁移说明](#52-后续更新代码)。ROS 包名、节点名、话题、编号协议和已保存的地图格式沿用上一版。

## 目录

- [1. 功能与命令速查](#1-功能与命令速查)
- [2. 运行环境](#2-运行环境)
- [3. 克隆项目](#3-克隆项目)
- [4. 安装依赖](#4-安装依赖)
- [5. 编译和更新](#5-编译和更新)
- [6. 雷达与底盘配置](#6-雷达与底盘配置)
- [7. 人工控制建图](#7-人工控制建图)
- [8. 保存地图与切换地图](#8-保存地图与切换地图)
- [9. 实车导航与编号指令](#9-实车导航与编号指令)
- [10. 使用现场地图进行导航仿真](#10-使用现场地图进行导航仿真)
- [11. 单独打开或关闭 RViz](#11-单独打开或关闭-rviz)
- [12. 停止进程与重新启动](#12-停止进程与重新启动)
- [13. 参数与环境变量](#13-参数与环境变量)
- [14. 运行状态检查与故障排查](#14-运行状态检查与故障排查)
- [15. 代码结构与测试](#15-代码结构与测试)

## 1. 功能与命令速查

以下命令在项目根目录执行，首次使用前先完成第 2 至第 6 节。

| 命令 | 功能 | 是否控制实车 |
| --- | --- | --- |
| `./lqy_mapping.sh --check` | 检查建图程序、Python 依赖、机器人模型和地图目录 | 否，不启动机器人节点 |
| `./lqy_mapping.sh` | 启动建图和 RViz，由人工控制机器人移动 | 串口桥默认开启；不自动生成探索目标 |
| `SENTRY_ENABLE_MCU_SERIAL=False ./lqy_mapping.sh` | 建图时不启动本项目的底盘串口桥，便于其他控制程序或下位机遥控 | 本项目不发送串口速度 |
| `./lqy_navigation.sh` | 加载最新地图，监听下位机编号，定位就绪后执行请求 | 是 |
| `./lqy_simulation.sh` | 同一份目标表，使用 ROS 指令或 RViz 选点仿真 | 否，虚拟底盘 |
| 三个启动脚本的 `--help` | 查看各自支持的命令格式 | 否 |
| 启动终端按一次 `Ctrl+C` | 正常退出；建图模式还会保存地图 | 退出当前会话 |

查看入口自带帮助：

```bash
./lqy_mapping.sh --help
./lqy_navigation.sh --help
./lqy_simulation.sh --help
```

三个启动脚本共享会话锁。同一地图根目录下，一次只运行建图、实车导航、仿真中的一个模式。建图结束不会自动切换导航，需要运行相应的导航脚本。

## 2. 运行环境

本文面向以下环境：

| 项目 | 要求或当前配置 |
| --- | --- |
| 系统 | Ubuntu 22.04，本文命令使用 Bash |
| ROS | 已安装 ROS 2 Humble，默认路径 `/opt/ros/humble` |
| MiniPC | 当前以 x86_64 平台的 ASUS NUC 为部署对象 |
| 雷达 | Livox MID-360，使用内置 IMU |
| 底盘 | 全向底盘，允许 `vx`、`vy` 和 `wz`，无需先朝向运动方向 |
| 串口 | 默认 `/dev/serial_port`，115200、8N1 |
| 可视化 | RViz，需要可访问的图形桌面会话 |
| 默认地图目录 | `~/sentry_maps`，独立于 Git 仓库 |

先确认 ROS 环境存在：

```bash
test -r /opt/ros/humble/setup.bash
source /opt/ros/humble/setup.bash
printenv ROS_DISTRO
```

最后一条应输出 `humble`。若缺少 `setup.bash`，先安装适用于 Ubuntu 22.04 的 ROS 2 Humble；下面的 ROS 软件包安装命令以 ROS 软件源已配置为前提。建议使用系统 Python 3，避免在 Conda 环境中编译或启动 ROS。

## 3. 克隆项目

系统尚未安装 Git 时先执行：

```bash
sudo apt update
sudo apt install -y git
```

然后克隆：

```bash
cd ~
git clone https://github.com/FelmundC/sentry_nav_071.git
cd ~/sentry_nav_071
git branch --show-current
```

本文对应 `main` 分支。下文统一使用 `~/sentry_nav_071`，若克隆到了其他位置，替换相应路径。

仓库已经包含 `third_party/small_gicp/` 源码和 Livox SDK 头文件、动态库，不需要再次克隆这两个依赖，也不需要执行子模块下载。建图产生的 PGM、YAML 和 PCD 不随代码仓库分发。

## 4. 安装依赖

### 4.1 安装基础工具和主要依赖

```bash
sudo apt update
sudo apt install -y \
  git build-essential cmake pkg-config util-linux psmisc \
  python3-pip python3-colcon-common-extensions python3-rosdep \
  python3-numpy python3-scipy python3-opencv python3-yaml python3-serial \
  libeigen3-dev libpcl-dev libgoogle-glog-dev libunwind-dev libapr1-dev \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-rviz2 \
  ros-humble-tf-transformations ros-humble-joint-state-publisher ros-humble-example-interfaces
```

机器人描述需要 `xmacro` 1.2.1：

```bash
python3 -m pip install --user xmacro==1.2.1
```

### 4.2 使用 rosdep 补齐各 ROS 包的依赖

首次使用 rosdep 时初始化；已经初始化的机器直接执行后面的 `rosdep update`：

```bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
cd ~/sentry_nav_071
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

检查是否仍有缺项：

```bash
rosdep check --from-paths src --ignore-src
```

`nav2_loopback_sim` 是仓库内的仿真包，`tf_transformations`、`transforms3d` 等依赖也由上述步骤安装。若 rosdep 报告缺少依赖或无法解析的键，先解决该错误，再进行编译。

## 5. 编译和更新

### 5.1 首次编译

```bash
cd ~/sentry_nav_071
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
./lqy_mapping.sh --check
```

`--base-paths src` 将 ROS 包的发现范围限定在 `src/`。`third_party/small_gicp/` 由重定位包的 CMake 自动引入，不需要单独运行一次 colcon 或安装其 Python 绑定。

如果编译时内存不足，可用串行执行和较低的单包编译并发重试：

```bash
MAKEFLAGS="-j2 -l2" CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src \
  --executor sequential --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 5.2 后续更新代码

**从旧目录升级**时，先正常退出旧会话，保留 `~/sentry_maps` 和自行修改的配置。源码位置已变，旧的 `build/` 和 `install/` 可能仍引用原路径。建议在干净的工作区用未加载旧环境的终端按 [第 5.1 节](#51-首次编译) 完整编译一次。日常更新使用本节末尾的命令。

本次保留三个根目录启动脚本、目标表、ROS 包名和已安装节点的可执行文件名。自定义脚本和部署配置按以下位置更新。

- 启动与任务代码移到 [src/application/](src/application/)。11 份参数源文件按功能放在 [config/params/](src/application/lqy_nav_bringup/config/params/)，见 [参数索引](#133-参数文件索引)。
- 地图工具移到 [tools/mapping/](tools/mapping/)，共享的 Shell 环境脚本移到 [tools/runtime/](tools/runtime/)。地图数据仍由 `SENTRY_MAP_ROOT` 指定。
- 如果装过 systemd 服务，把现有单元的 `ExecStartPre` 更新为 `/bin/bash <仓库绝对路径>/deploy/systemd/lqy_boot_check.sh`，按实际路径替换占位符，执行 `sudo systemctl daemon-reload`。保留本机用户、串口和显示设置，避免同时启用两份服务。

从更早的文件命名版本迁移时，按下表核对快捷方式和自定义启动脚本。

| 用途 | 旧文件 | 新文件 |
| --- | --- | --- |
| 建图 | `start_mapping.sh` | [lqy_mapping.sh](lqy_mapping.sh) |
| 实车导航 | `start_navigation.sh` | [lqy_navigation.sh](lqy_navigation.sh) |
| 导航仿真 | `start_navigation_sim.sh` | [lqy_simulation.sh](lqy_simulation.sh) |
| 下位机编号和坐标 | `config/navigation_targets.yaml` | [config/lqy_targets.yaml](config/lqy_targets.yaml) |
| 建图与实车 launch | `rm_navigation_reality_launch.py` | [lqy_hardware.launch.py](src/application/lqy_nav_bringup/launch/lqy_hardware.launch.py) |
| 仿真 launch | `map_simulation_launch.py` | [lqy_simulation.launch.py](src/application/lqy_nav_bringup/launch/lqy_simulation.launch.py) |
| 自启服务模板 | `sentry-navigation.service` | [lqy_navigation.service](deploy/systemd/lqy_navigation.service) |

旧入口没有保留别名。使用 `SENTRY_TARGET_CONFIG` 的机器请同步更新目标表路径。自定义完整参数文件还需核对 MID-360 配置和行为树路径，见 [第 13.3 节](#133-参数文件索引)。

如果从更早版本迁移，按下表核对自定义 launch 和配置中的 ROS 包名和插件。

| ROS 包 | 用途 | 修改位置 |
| --- | --- | --- |
| `lqy_nav_bringup` | 实车、仿真与参数装配 | [launch](src/application/lqy_nav_bringup/launch)、[分项参数](src/application/lqy_nav_bringup/config/params) |
| `lqy_sentry_nav` | 编号任务、串口桥、初始定位与地图记录 | [scripts](src/application/lqy_sentry_nav/scripts) |
| `lqy_nav2_plugins` | 规划、代价地图和恢复行为 | [插件注册与源码](src/navigation/lqy_nav2_plugins) |
| `lqy_omni_pid_pursuit_controller` | 全向底盘跟踪控制 | [控制器](src/navigation/lqy_omni_pid_pursuit_controller) |
| `lqy_robot_description` | 车体模型与雷达安装位置 | [模型](src/robot/lqy_robot_description) |

完成此次迁移之后，日常更新前正常退出正在运行的会话，再执行以下命令。

```bash
cd ~/sentry_nav_071
git status --short
git pull --ff-only
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
./lqy_mapping.sh --check
```

如果 `git pull` 因本地修改而失败，先检查并保存自己的修改，不要直接覆盖。地图放在 `~/sentry_maps`，正常拉取和编译不会改写地图。

### 5.3 新终端的环境

三个 `.sh` 入口会自行加载 ROS 和工作区环境。手动运行 `ros2` 排查命令或直接调用 launch 时，新终端先执行：

```bash
cd ~/sentry_nav_071
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 6. 雷达与底盘配置

### 6.1 MID-360 网络

当前配置文件为 [lqy_mid360.json](src/application/lqy_nav_bringup/config/reality/lqy_mid360.json)：

| 项目 | 当前值 |
| --- | --- |
| MiniPC 接雷达的有线网卡 IPv4 | `192.168.1.50` |
| 雷达 IPv4 | `192.168.1.113` |
| 雷达侧命令、推送、点云、IMU 端口 | `56100`、`56200`、`56300`、`56400` |
| 主机侧对应接收端口 | `56101`、`56201`、`56301`、`56401` |

SSH 或 NoMachine 使用的 Wi-Fi 地址可以是其他网段；雷达有线网口仍需与此 JSON 配置一致。查看网卡和测试雷达：

```bash
ip -br address
ping -c 4 192.168.1.113
```

若雷达网口尚未配置地址，可以先临时添加。以下 `enp1s0` 是示例，必须替换为 `ip -br address` 中实际接雷达的网卡名；已有该地址时不用重复添加：

```bash
LIDAR_IFACE=enp1s0
sudo ip address add 192.168.1.50/24 dev "$LIDAR_IFACE"
sudo ip link set "$LIDAR_IFACE" up
```

以上地址配置只用于当前开机周期，长期使用请在系统网络设置中配置静态 IPv4。更换雷达地址或主机有线地址后，修改 JSON 中的 `lidar_configs` 和相应 `host_net_info`，然后重新编译、重新启动。`ping` 通只说明网络可达，还要用第 14 节的命令确认点云与 IMU 正在发布。

### 6.2 雷达安装外参

当前机器人模型 [lqy_sentry_robot.sdf.xmacro](src/robot/lqy_robot_description/resource/xmacro/lqy_sentry_robot.sdf.xmacro) 使用：

| 项目 | 当前值 |
| --- | --- |
| 相对车体中心 X | `-0.07 m` |
| 相对车体中心 Y | `0 m` |
| 雷达坐标原点离地高度 | `0.52 m` |
| 绕 X 轴倒装 | `3.14 rad`，约 180° |
| `chassis` 原点离地高度 | `0.077 m` |
| 雷达相对 `chassis` 的 Z | `0.443 m` |
| 机器人半径 | `0.32 m` |

车体安装外参与 Point-LIO 中雷达/内置 IMU 的相对标定是两件事。不要把离地高度直接填写到 `mapping.extrinsic_T`。安装位置变化后重新建图，并核对 RViz 中的模型、点云和地面方向。

### 6.3 底盘串口

查看当前设备和串口权限：

```bash
ls -l /dev/serial_port
ls -l /dev/serial/by-id/
groups
```

`/dev/serial_port` 是原机器上的设备路径或别名，新机器不一定存在。可通过环境变量指定真实设备，不必建立同名别名：

```bash
SENTRY_SERIAL_PORT=/dev/ttyUSB0 ./lqy_mapping.sh
SENTRY_SERIAL_PORT=/dev/ttyUSB0 ./lqy_navigation.sh
```

两个命令是不同会话的使用示例，不要同时启动；设备名和目标坐标均需替换。长期使用优先选择 `/dev/serial/by-id/` 下的稳定路径。

如果当前用户没有串口访问权限：

```bash
sudo usermod -aG dialout "$USER"
```

退出当前登录并重新登录后生效。串口桥默认以 50 Hz 发送速度，接收 `/cmd_vel`；超过 0.5 秒没有新速度命令时发送停车速度。建图模式保留 `0.3 m/s` 和 `0.1 rad/s` 的低速补偿。导航模式按控制器实际减速值下发，核对 `/mcu/cmd_vel_effective` 和实车低速响应。

## 7. 人工控制建图

### 7.1 检查后启动

```bash
cd ~/sentry_nav_071
./lqy_mapping.sh --check
./lqy_mapping.sh
```

`--check` 只检查已安装的建图程序、Python 依赖、实际机器人模型展开和地图目录写入能力，不启动节点或驱动机器人。正常建图会打开 RViz、启动雷达、Point-LIO、二维 SLAM 和地图缓存，自主探索默认关闭，不自动发送探索目标。

启动后先保持机器人静止，等 IMU 初始化和点云显示正常，再由人工控制机器人缓慢移动采集场地。在 RViz 中观察 `/map` 是否随移动扩展、点云是否与墙面吻合。建图时不需要填写目标坐标。

### 7.2 由其他程序或下位机直接遥控建图

本项目串口桥默认仍会运行，包括发送超时停车速度。若遥控由其他程序或下位机直接接管，应关闭本项目串口桥后再启动建图，避免同时使用同一控制链路：

```bash
SENTRY_ENABLE_MCU_SERIAL=False ./lqy_mapping.sh
```

此时雷达、IMU、建图、RViz 和退出保存仍运行，本项目不打开底盘串口。仓库未提供绑定某款手柄或遥控器的程序，人工移动命令由实际底盘控制系统提供。

### 7.3 不打开 RViz 的建图

```bash
SENTRY_USE_RVIZ=False ./lqy_mapping.sh
```

需要同时关闭串口桥时，可将环境变量写在同一条命令前：

```bash
SENTRY_USE_RVIZ=False SENTRY_ENABLE_MCU_SERIAL=False ./lqy_mapping.sh
```

### 7.4 结束建图

先停止人工移动，然后在启动建图的终端按一次 `Ctrl+C`，等待进程和保存完成。成功时终端会显示类似：

```text
Map saved: /home/用户名/sentry_maps/map_时间_随机后缀/map.yaml
Point cloud saved: /home/用户名/sentry_maps/map_时间_随机后缀/map.pcd
The next navigation or simulation start will use this validated map.
```

不要在保存过程中直接断电或使用 `kill -9`。退出后的下一步由你选择：第 9 节的实车导航，或第 10 节的导航仿真。

## 8. 保存地图与切换地图

### 8.1 保存位置和自动加载规则

每次建图使用新目录，默认结构如下：

```text
~/sentry_maps/
├── latest.json
├── .navigation.lock
├── map_时间_随机后缀/
│   ├── map.pgm
│   ├── map.yaml
│   └── map.pcd
└── 其他历史建图目录/
```

| 文件 | 用途 |
| --- | --- |
| `map.pgm` | 二维栅格图像 |
| `map.yaml` | 图像文件名、分辨率、地图原点等地图配置 |
| `map.pcd` | 三维点云地图，实车重定位使用 |
| `latest.json` | 最近一次成功保存并校验的地图记录，含路径、大小和 SHA-256 |

二维地图记录节点在退出时保存缓存的 PGM/YAML，Point-LIO 在退出时保存 PCD。只有建图进程正常结束或响应用户的停止请求退出，且地图文件校验通过，才更新 `latest.json`。若退出时报错，即使生成了文件也继续使用上一次选中的地图。检查包括可读取的地图及有效自由栅格、二进制 PCD 的字段与数据长度、至少 1000 个点等；文件完整不代表地图几何质量合格。

实车导航和仿真脚本都读取这个记录，并再次校验文件。它们选择的是“最近一次完整保存并选中的地图”，不是简单按文件夹时间排序。仿真使用 PGM/YAML，但当前入口仍要求该次建图的 PCD 完整。

### 8.2 查看当前选中的地图

```bash
cd ~/sentry_nav_071
python3 -m json.tool "${SENTRY_MAP_ROOT:-$HOME/sentry_maps}/latest.json"
python3 tools/mapping/lqy_map_manifest.py select --manifest "${SENTRY_MAP_ROOT:-$HOME/sentry_maps}/latest.json"
```

第二条命令校验成功后依次输出 YAML、PCD 的绝对路径，失败则输出原因并返回非零状态。

### 8.3 使用自定义地图根目录

先让三个模式使用同一地图根目录：

```bash
export SENTRY_MAP_ROOT="$HOME/competition_maps"
./lqy_mapping.sh
```

保存并退出后，在同一环境中执行 `./lqy_navigation.sh` 或 `./lqy_simulation.sh`。新终端也要设置同样的 `SENTRY_MAP_ROOT`，否则会使用默认的 `~/sentry_maps`。

### 8.4 手动选择一套历史地图

先停止当前会话。以下路径中的 `map_实际历史目录` 要替换为已有目录；YAML、PGM 和 PCD 必须属于同一次建图，并保持 YAML 对本目录 PGM 的引用：

```bash
cd ~/sentry_nav_071
python3 tools/mapping/lqy_map_manifest.py record \
  --manifest "${SENTRY_MAP_ROOT:-$HOME/sentry_maps}/latest.json" \
  --map "$HOME/sentry_maps/map_实际历史目录/map.yaml" \
  --pcd "$HOME/sentry_maps/map_实际历史目录/map.pcd"
```

成功后，下一次导航和仿真将使用这套地图。这个命令会重新校验文件并更新记录，不负责把不同来源的二维图和三维图对齐。不要仅修改 `latest.json` 中的路径或校验值；地图被改动、移动或复制后，应确认配套关系，再使用此命令重新登记。

## 9. 实车导航与编号指令

### 9.1 下位机怎么发

先完成第 5 节编译和第 6 节硬件配置，确认第 8 节的地图有效。在项目根目录执行 `./lqy_navigation.sh`。启动只加载地图、重定位和监听。等待串口打开和 `Listening for MCU commands` 日志，再发送一行十进制文本。串口打开前发出的单次命令无法补收。

| 下位机文本 | 线上字节（十六进制） | 默认动作 | 修改方法 |
| --- | --- | --- | --- |
| `0\n` | `30 0A` | 回本张地图记录的建图起点 | `0: mapping_start`，也可直接填 `[x, y]` |
| `1\n` | `31 0A` | 去 PGM 矩形的几何中心，已计入分辨率、地图原点和旋转 | `1: map_center`，场地不居中时改成实测坐标 |
| `2\n` | `32 0A` | 去旧场地的 `(7.12, 1.52)` 米 | 修改 `2: [7.12, 1.52]` |
| `-1\n` | `2D 31 0A` | 取消本节点的待发或在途任务，回空闲 | 固定保留，不能用作目标编号 |

协议采用 `115200 8N1`，支持 LF 和 CRLF。STM32 示例为 `HAL_UART_Transmit(&huart1, (uint8_t *)"1\n", 2, 100)`，按实际串口替换 `huart1`。`\n` 是一个换行字节。请勿把单字节 `0x01`、状态码或心跳 `0` 当作空闲消息。**0 会触发返航。** 下行速度沿用原来的 15 字节帧，依次为 `0xA5`、小端 float32 的 `vx, vy, wz`、小端 CRC16。状态由 ROS 话题发布，未新增串口回执帧。`-1` 是 Nav2 取消请求，不能替代独立急停。

- 发送 `2` 可直接去 2 号点。途中改发 `0` 会请求取消旧任务，旧任务结束后只下发最新目标。无需经过 1 号点。
- 定位未就绪时保留最新编号。途中丢失定位会请求取消，恢复后继续最近的请求。发送 `-1` 可清空它。
- 到达后不会自动切点。相同编号重复发送只执行一次，包括到达或失败后。再次执行同一编号可先发 `-1` 再发该编号。未知编号和乱码行不会改变任务。
- RViz 手动目标和下位机共用 Nav2，调试时一次只用一种目标来源。`-1` 只取消本节点持有的动作。

### 9.2 改坐标、加编号和补录起点

直接修改根目录的 [config/lqy_targets.yaml](config/lqy_targets.yaml)，重启导航生效，无需重新编译。编号为不加引号的非负整数，坐标用 `map` 系的米。每个编号只能出现一次，重复时启动脚本会指出编号与行号并退出。下例末行演示新增 3 号点。

```yaml
targets:
  0: mapping_start
  1: map_center
  2: [7.12, 1.52]
  3: [4.00, -0.50]
```

也可以按场地分文件，用 `SENTRY_TARGET_CONFIG="$HOME/field.yaml" ./lqy_navigation.sh` 选取。切换地图后要核对固定坐标，中心可能在墙或未知区，规划器会拒绝不可通行的终点。用 RViz 的 `Publish Point` 配合 `ros2 topic echo /clicked_point` 读取 `map` 坐标。目标只要求 XY 到位，当前不指定停车朝向。

新建图时先让车停在起点，看到 `Mapping start captured in odom` 后再移动车辆。保存时将首个车心位置换算成 `map.yaml` 的 `mapping_start.position`。它与本次开机位置和 YAML 的 `origin` 含义不同。旧图缺少该字段时，指令 0 会报告 `missing_home`，其他目标仍可使用。下面的 `X`、`Y` 必须替换成核实过的实数。停止导航后运行，工具会同步更新地图清单。

```bash
python3 tools/mapping/lqy_map_manifest.py set-start --manifest "${SENTRY_MAP_ROOT:-$HOME/sentry_maps}/latest.json" --x X --y Y
```

可以在启动前查看解析后的每个目标。输出中 `null` 表示缺少建图起点。

```bash
selected="$(python3 tools/mapping/lqy_map_manifest.py select --manifest "${SENTRY_MAP_ROOT:-$HOME/sentry_maps}/latest.json")"
mapfile -t files <<< "$selected"
python3 src/application/lqy_sentry_nav/scripts/navigation/lqy_command_router.py \
  --config "${SENTRY_TARGET_CONFIG:-$PWD/config/lqy_targets.yaml}" --map-yaml "${files[0]}" --check
```

### 9.3 怎么看状态

```bash
ros2 topic echo /app/nav_command
ros2 topic echo /command_nav/status --qos-durability transient_local
```

两个命令分别在已加载 ROS 环境的终端运行。`requested` 为最新编号，`active` 为尚未结束的动作所属编号，`target` 为请求的地图坐标。状态仅在发生变化时发布。`reason` 记录等待、取消或结束的具体原因，无附加信息时为 `null`。

| `state` | 含义与下一步 |
| --- | --- |
| `idle` | 没有请求，等待下位机指令 |
| `queued` | 已记录编号，等待调度 |
| `waiting_ready` | 等定位、TF 和 Nav2，就绪后自动下发 |
| `sending` | 已向 `navigate_to_pose` 提交，等待接受 |
| `navigating` | 正在前往当前点并周期重规划 |
| `stopping` | 已清空目标，准备取消原动作 |
| `canceling` | 已请求取消，等待旧动作结束 |
| `cancel_pending` | Nav2 未确认取消，仍等旧动作结束，避免同时下发两个目标 |
| `arrived` | Nav2 报告到达，等待新编号 |
| `missing_home` | 当前地图缺少起点，按 9.2 补录或改为固定点 |
| `rejected` | 动作未被 Nav2 接受，检查生命周期和日志 |
| `failed` | 导航执行失败，检查起终点、墙距、通道和定位，再换编号或重新触发 |
| `canceled` | 动作被外部取消，等待新的请求 |

| `reason` | 排查方向 |
| --- | --- |
| `localization_no_message`、`localization_timeout`、`localization_not_ready` | 分别表示从未收到定位状态、状态更新中断、定位节点明确报告尚未就绪 |
| `bt_navigator_state_unavailable`、`bt_navigator_<状态>`、`navigate_to_pose_unavailable` | 依次检查生命周期查询、节点是否激活、动作服务是否可用 |
| `tf_unavailable`、`tf_stale`、`tf_in_future` | 检查 `map ← gimbal_yaw_fake` 变换是否存在、时间戳是否过旧或超前 |
| `target_changed`、`stop_requested` | 分别表示切换编号或收到 `-1` |
| `action_status=4/5/6` | 分别为已到达、已取消、执行失败。若 Nav2 返回错误码和说明，会附在同一条日志中。单凭 6 无法判断在哪个模块失败 |

因定位等条件暂时丢失而取消时，只有 Nav2 确认取消才会重新调度原目标。若取消过程中先收到到达或失败结果，保留实际结果，持续发送同一编号不会重跑。

编号和动作切换代码在 [lqy_command_router.py](src/application/lqy_sentry_nav/scripts/navigation/lqy_command_router.py)。新增普通目标只改 YAML。规划频率和重试次数在 [lqy_command.xml](src/application/lqy_nav_bringup/behavior_trees/lqy_command.xml)，当前每秒重规划 3 次，失败后每隔 300 ms 最多重试 3 次。

## 10. 使用现场地图进行导航仿真

### 10.1 启动并在 RViz 点击目标

建图已完整保存并退出后：

```bash
cd ~/sentry_nav_071
./lqy_simulation.sh
```

仿真自动加载同一个 `latest.json` 指向的地图，先启动地图服务、机器人模型、虚拟底盘和 RViz；放置虚拟机器人后再启动 Nav2。

1. 用 **2D Pose Estimate** 在地图可通行区域放置虚拟机器人，拖动箭头指定朝向。
2. 等待终端出现 `Simulation Nav2 active`，RViz 的 Navigation 状态变为 Active。
3. 用 **Nav2 Goal** 点击目标，观察规划路径和虚拟机器人运动。
4. 结束时在启动终端按 `Ctrl+C`。

刚启动时没有虚拟初始位姿，Nav2 会保持等待，不会开始规划或执行编号任务。每次重新启动仿真都需要重新设置 **2D Pose Estimate**；箭头应放在本次地图的已知可通行区域。仅打开地图或点击 **Nav2 Goal** 不能代替设置初始位姿。

### 10.2 仿真发送编号

完成 10.1 的初始位姿设置后，在另一个加载了工作区的终端运行。下面每行单独执行，观察状态再发下一条。中途改发别的编号可测试改道。

```bash
ROS_DOMAIN_ID=71 ros2 topic pub --once /app/nav_command std_msgs/msg/String "{data: '1'}"
ROS_DOMAIN_ID=71 ros2 topic pub --once /app/nav_command std_msgs/msg/String "{data: '2'}"
ROS_DOMAIN_ID=71 ros2 topic pub --once /app/nav_command std_msgs/msg/String "{data: '0'}"
ROS_DOMAIN_ID=71 ros2 topic pub --once /app/nav_command std_msgs/msg/String "{data: '-1'}"
ROS_DOMAIN_ID=71 ros2 topic echo /command_nav/status --qos-durability transient_local --once
```

`std_msgs/String` 内只放编号。串口层已负责按换行拆分。仿真不打开真实串口，发出的速度只进入 `/sim/cmd_vel`。

### 10.3 ROS 域与仿真范围

仿真默认使用独立的 `ROS_DOMAIN_ID=71`，速度输出为 `/sim/cmd_vel`，不启动真实雷达和底盘串口。脚本拒绝使用与当前终端实车 ROS 域相同的域；也可以指定其他域：

```bash
SENTRY_SIM_DOMAIN_ID=72 ./lqy_simulation.sh
```

用其他终端查看仿真时，在该条命令前设置相同的域，例如默认仿真：

```bash
ROS_DOMAIN_ID=71 ros2 node list
ROS_DOMAIN_ID=71 ros2 topic echo /odometry --once
ROS_DOMAIN_ID=71 ros2 topic echo /sim/cmd_vel
```

不必将整个终端永久 `export ROS_DOMAIN_ID=71`，否则再启动默认仿真脚本时，它会因检测到相同域而拒绝运行。若修改了 `SENTRY_SIM_DOMAIN_ID`，上面的检查命令也改为对应数字。

仿真复用实车规划器、控制器、速度平滑、半径和膨胀配置，通过覆盖文件把地形点云层替换为地图与虚拟扫描层。模型沿用实际雷达安装姿态，虚拟扫描使用水平的 `sim_scan` 坐标系，避免倒装雷达使模拟扫描翻转。仿真使用墙钟时间，不依赖 `/clock`。

这是二维运动学仿真，适合验证地图、路径、全向运动和任务顺序，不模拟实体碰撞、轮胎打滑、惯性、移动行人、真实雷达噪声或三维点云重定位。仿真表现不能代替实车避障、制动和重定位验证。

## 11. 单独打开或关闭 RViz

三个启动脚本默认都会打开 RViz，正常使用不需要再启动第二个窗口。若启动时设置了 `SENTRY_USE_RVIZ=False`，可在有图形会话的终端补开窗口。

实车建图或导航的 RViz：

```bash
source /opt/ros/humble/setup.bash
source ~/sentry_nav_071/install/setup.bash
ros2 launch lqy_nav_bringup lqy_rviz.launch.py
```

默认仿真域的 RViz：

```bash
ROS_DOMAIN_ID=71 rviz2 -d \
  "$(ros2 pkg prefix --share lqy_nav_bringup)/rviz/lqy_simulation.rviz"
```

仅关闭当前用户的所有 RViz 窗口：

```bash
pkill -INT -x rviz2
```

关闭 RViz 不等于停止导航或编号任务。若要让整套会话退出，使用下一节的命令。SSH 下 RViz 未显示时，检查当前终端是否能访问 MiniPC 的图形会话，可先查看 `echo "$DISPLAY"`；不要仅靠启动 RViz 判断导航是否正在运行。

## 12. 停止进程与重新启动

### 12.1 推荐方式

在启动终端按一次 `Ctrl+C`，等待会话退出。建图还要等 PGM/YAML/PCD 保存完成，然后才能重新启动另一模式。编号任务完成后 Nav2 仍运行，也要退出后再启动新的整套会话。

### 12.2 从另一个终端统一请求退出

查看本项目启动进程：

```bash
pgrep -af 'tools/mapping/lqy_mapping_session[.]py|ros2 launch lqy_nav_bringup'
```

一条命令向建图会话管理程序、实车 launch 和仿真 launch 发送正常中断请求：

```bash
pkill -INT -f -- 'tools/mapping/lqy_mapping_session[.]py|ros2 launch lqy_nav_bringup (lqy_hardware[.]launch[.]py|lqy_simulation[.]launch[.]py)'
```

该命令会影响当前用户下匹配这些入口的所有会话。没有匹配进程时，`pkill` 返回 1；匹配成功只表示信号已发出，还需等待节点关闭和地图保存，再检查进程。它不清理其他项目或其他方式单独启动的节点。

如果只想退出一个会话，先查看实际 PID，再发送信号。下例中的 `12345` 必须替换为上面查到的 PID：

```bash
kill -INT 12345
```

建图会话管理程序也接受 `SIGTERM`，会转换为对子 launch 的正常 `SIGINT` 并等待保存。

### 12.3 会话锁仍被占用

```bash
fuser -v "${SENTRY_MAP_ROOT:-$HOME/sentry_maps}/.navigation.lock"
```

锁随进程持有的文件描述符释放；锁文件留在目录里是正常的。查找并结束占用它的旧会话，不要删除锁文件来绕过并发保护。不同 `SENTRY_MAP_ROOT` 的锁相互独立，也不会保护直接手动运行的 launch。

### 12.4 保存运行日志

需要同时看终端并记录日志时，例如建图：

```bash
mkdir -p "$HOME/sentry_run_logs"
./lqy_mapping.sh 2>&1 | tee "$HOME/sentry_run_logs/mapping_$(date +%Y%m%d_%H%M%S).log"
```

实车导航或仿真可将上述入口换为对应命令。ROS 自身日志默认还保存在 `~/.ros/log/`。带管道启动时仍在该启动终端按 `Ctrl+C`，等待保存完成。

## 13. 参数与环境变量

### 13.1 启动脚本环境变量

推荐将变量写在单条命令前，这样不会影响其他终端或后续模式。

| 变量 | 默认值 | 用途 |
| --- | --- | --- |
| `SENTRY_ROS_SETUP` | `/opt/ros/humble/setup.bash` | ROS 环境文件 |
| `SENTRY_INSTALL_SETUP` | 项目根目录下的 `install/setup.bash` | 本工作区环境文件 |
| `SENTRY_MAP_ROOT` | `$HOME/sentry_maps` | 保存地图、`latest.json` 和会话锁的位置 |
| `SENTRY_USE_RVIZ` | `True` | 三个脚本是否打开 RViz |
| `SENTRY_ENABLE_MCU_SERIAL` | `True` | 建图/实车导航是否启动串口桥；仿真不使用它 |
| `SENTRY_SERIAL_PORT` | `/dev/serial_port` | 建图/实车导航的串口设备 |
| `SENTRY_AUTO_EXPLORE` | `False` | 建图的探索开关，当前使用方式保持 `False` |
| `SENTRY_TARGET_CONFIG` | 项目根目录的 `config/lqy_targets.yaml` | 实车和仿真共用的编号目标表 |
| `SENTRY_SIM_DOMAIN_ID` | `71` | 仿真 ROS 域，取 0 至 232 且须不同于当前终端实车域 |
| `ROS_DOMAIN_ID` | 未设置时通常为 `0` | 实车 ROS 域；检查命令要与所观察的会话一致 |

若以前在终端导出了自主探索开关，可以明确覆盖：

```bash
SENTRY_AUTO_EXPLORE=False ./lqy_mapping.sh
```

### 13.2 常用 launch 参数

根目录脚本会自动传入地图路径。如果直接运行 `ros2 launch lqy_nav_bringup lqy_hardware.launch.py`，必须指定 `map:=<YAML绝对路径>` 和 `prior_pcd_file:=<PCD绝对路径>`。建图时两者为输出路径，导航时为同一次建图的输入路径。已移除原来按 `world` 拼接的默认路径，仓库不附带比赛地图。

以下命令演示如何从根目录脚本传入其他 launch 参数。

```bash
./lqy_mapping.sh use_rviz:=False
./lqy_navigation.sh use_composition:=False
./lqy_navigation.sh mcu_serial_baudrate:=115200
```

| 参数 | 当前默认值 | 功能 |
| --- | --- | --- |
| `use_rviz` | `True` | 显示 RViz |
| `use_composition` | `True` | 使用 ROS 组件容器；排查独立节点时可设 `False` |
| `use_respawn` | `False` | 非组件模式下支持的节点是否异常重启 |
| `params_file` | 构建生成的 `config/reality/nav2_params.yaml` 安装路径 | 用一份完整的 ROS 2 参数文件替换默认配置，不能只传单个分文件 |
| `enable_pgm_initial_pose` | `True` | 实车导航启动二维地图初始位姿辅助程序 |
| `enable_auto_explore` | `False` | 建图自主探索开关，当前保持关闭 |
| `mapping_bringup_delay_sec` | `3.0` | 建图处理链在雷达驱动之后的启动延时 |
| `mcu_serial_port` | `/dev/serial_port` | 底盘串口路径 |
| `mcu_serial_baudrate` | `115200` | 底盘串口波特率 |
| `mcu_serial_read_mode` | `line` | 上行串口解析方式，`line` 或 `binary` |
| `mcu_line_numeric_mode` | `command` | 行模式数字消息如何分类，`command`、`status` 或 `both` |
| `mcu_cmd_send_rate_hz` | `50.0` | 下行速度发送频率 |
| `forward_only_enabled` | `False` | 仅前向运动限制；当前全向底盘保持关闭 |

全部 launch 参数及说明可在已编译环境中查看，此命令不启动机器人：

```bash
ros2 launch lqy_nav_bringup lqy_hardware.launch.py --show-args
ros2 launch lqy_nav_bringup lqy_simulation.launch.py --show-args
```

建图和导航脚本管理地图、模式和目标表。直接使用 `ros2 launch` 时需显式传入 `enable_command_nav:=True target_config:=/绝对路径/lqy_targets.yaml` 才会启用编号监听。仿真脚本只接受 `use_rviz:=True/False`，其余参数使用环境变量或修改仿真配置。

### 13.3 参数文件索引

在 [config/params/](src/application/lqy_nav_bringup/config/params/) 按功能修改参数。每个文件开头都写明用途。建图、实车导航和仿真共用这套基础配置。

| 文件 | 主要用途 | ROS 节点 |
| --- | --- | --- |
| [`lqy_lidar_odometry.yaml`](src/application/lqy_nav_bringup/config/params/perception/lqy_lidar_odometry.yaml) | 雷达与里程计 | `livox_ros_driver2`、`point_lio`、`loam_interface`、`sensor_scan_generation` |
| [`lqy_terrain.yaml`](src/application/lqy_nav_bringup/config/params/perception/lqy_terrain.yaml) | 地形与障碍提取 | `terrain_analysis`、`terrain_analysis_ext` |
| [`lqy_mapping.yaml`](src/application/lqy_nav_bringup/config/params/mapping/lqy_mapping.yaml) | 二维建图与地图读写 | `pointcloud_to_laserscan`、`slam_toolbox`、`map_server`、`map_saver` |
| [`lqy_initial_pose.yaml`](src/application/lqy_nav_bringup/config/params/localization/lqy_initial_pose.yaml) | PGM 初始定位 | `rm071_pgm_initial_pose` |
| [`lqy_gicp.yaml`](src/application/lqy_nav_bringup/config/params/localization/lqy_gicp.yaml) | 三维点云重定位 | `small_gicp_relocalization` |
| [`lqy_costmaps.yaml`](src/application/lqy_nav_bringup/config/params/navigation/lqy_costmaps.yaml) | 局部与全局代价地图 | `local_costmap`、`global_costmap` |
| [`lqy_planner.yaml`](src/application/lqy_nav_bringup/config/params/navigation/lqy_planner.yaml) | 全局路径规划与路径平滑 | `planner_server`、`smoother_server` |
| [`lqy_controller.yaml`](src/application/lqy_nav_bringup/config/params/navigation/lqy_controller.yaml) | 局部跟踪与到点判断 | `controller_server` |
| [`lqy_velocity.yaml`](src/application/lqy_nav_bringup/config/params/robot/lqy_velocity.yaml) | 底盘速度输出 | `fake_vel_transform`、`velocity_smoother` |
| [`lqy_behaviors.yaml`](src/application/lqy_nav_bringup/config/params/navigation/lqy_behaviors.yaml) | 导航行为与恢复 | `bt_navigator`、`behavior_server`、`waypoint_follower` |
| [`lqy_teleop.yaml`](src/application/lqy_nav_bringup/config/params/robot/lqy_teleop.yaml) | 手柄遥控 | `lqy_teleop_twist_joy_node` |

**改完参数后**，已完成第 5 节首次编译的工作区只需重新编译启动包。即使用了 `--symlink-install`，也要执行这一步并重启对应的导航或建图进程。

```bash
cd ~/sentry_nav_071
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --base-paths src --packages-select lqy_nav_bringup --symlink-install
source install/setup.bash
# 查看本次编译生成的完整配置
less "$(ros2 pkg prefix --share lqy_nav_bringup)/config/reality/nav2_params.yaml"
```

构建时，[合并脚本](src/application/lqy_nav_bringup/tools/lqy_compose_params.py) 按相对路径排序，递归读取该目录下的 `*.yaml`。每个顶层节点完整放在一个文件中，重名会报出冲突文件。新增或删除文件后重新编译即可。旧路径 `config/reality/nav2_params.yaml` 只用于安装后的兼容入口，直接修改生成文件会在下次构建时被覆盖。

以下配置独立加载，不会合并进基础参数。

- [目标编号](config/lqy_targets.yaml) 对应下位机的目标命令，见第 9 节。
- [仿真覆盖](src/application/lqy_nav_bringup/config/simulation/lqy_simulation.yaml) 只在仿真时覆盖模拟扫描、代价地图观测源和速度话题。
- [自主探索](src/application/lqy_nav_bringup/config/common/lqy_exploration.yaml) 用于可选的探索模式。
- [机器人模型](src/robot/lqy_robot_description/params/lqy_robot_description.yaml) 设置关节和坐标变换的发布频率。雷达外参见第 6 节。

### 13.4 车体、窄通道和速度

车体尺寸与膨胀层改 `lqy_costmaps.yaml` 里的局部和全局两处。每侧净距 `clearance` 同步改 `lqy_planner.yaml` 和 `lqy_controller.yaml`。平移限速同步改 `lqy_controller.yaml` 和 `lqy_velocity.yaml`。下表省略 `ros__parameters`。

| 位置与参数 | 默认值 | 什么时候改 |
| --- | --- | --- |
| `local_costmap`、`global_costmap` 的 `robot_radius` | 均为 `0.32 m` | 按旋转中心到最外沿的最大水平距离填写，包含装甲、轮子和突出的机构。若实测外包圆直径为 0.60 m，两处改为 `0.30` |
| 两张图的 `footprint_padding` | `0.0 m` | 额外轮廓扩张，已在下行明确设置净空，避免重复加同一余量 |
| `planner_server.GridBased.clearance` 与 `controller_server.FollowPath.clearance` | 均为 `0.02 m` | 每侧额外净空。实车定位、墙面建图和横向跟踪误差大时需增加，两处同步 |
| 两张图的 `inflation_layer.inflation_radius / cost_scaling_factor` | `0.55 m / 5.0` | 软代价作用范围与衰减。增大前者使更远的墙参与选路，增大后者使代价随距离衰减更快 |
| `planner_server.GridBased.cost_weight` | `3.0` | 越大越偏向宽通道，减小能降低绕远倾向。设为 0 仍检查车体 |
| `slam_toolbox.resolution`、全局及局部 `resolution` | `0.05 / 0.05 / 0.025 m` | 旧图墙体过厚时检查原图。更细建图可试 0.025 m 并重建地图，单改局部图无法恢复已丢失的空隙 |
| 全局、局部 `update_frequency` | `5 / 8 Hz` | 动态物体更新。局部窗口 `width / height` 为 5 m，须覆盖车体和刹车距离 |
| 两张图的 `intensity_voxel_layer` 和 `terrain_map(_ext)` | 高度 `0.08–2.0 m`，地形强度 `0.1–2.0`，最近 `0.30 m`，局部最远 `5 m`、全局 `10 m` | 用实际地形点云核对低障碍物。`origin_z=0`、`z_resolution=0.05`、`z_voxels=16` 还限制了可落入体素的高度，不能只调上限。`self_filter_radius` 默认 0，勿通过加大盲区打通窄路 |
| `terrain_analysis / terrain_analysis_ext` | `scanVoxelSize=0.05 / 0.10`，`decayTime=0.5 / 0.2 s` | 点云密度与历史保留。拖影先检查外参和时间同步 |
| `controller_server.command_goal_checker` | `xy_goal_tolerance=0.20 m`，`yaw_goal_tolerance=6.28 rad` | 编号目标的到达半径与朝向容差。RViz 普通目标单用 `general_goal_checker` 的 0.35 m |
| `FollowPath.final_stop_distance` | `0.15 m` | 停车距离应小于到达半径，缩小到达半径时同步减小 |
| `FollowPath.v_linear_max / v_linear_min`，`velocity_smoother.max_velocity / min_velocity` | 平移 `±1.5 m/s` | 限速时同步改控制器和速度平滑器的 X、Y 限值。先低速测量跟踪误差和停车距离 |
| `FollowPath.near_obstacle_cost_threshold / near_obstacle_max_linear_speed` | `160 / 0.4 m/s` | 靠墙和过窄道时的限速。减小阈值会提前减速 |
| `FollowPath.min_lookahead_dist / max_lookahead_dist / lookahead_time` | `0.40 / 0.45 m / 0.5 s` | 前视距离。转角直线切墙时自动逐次减半，最小尝试到约 5 cm |
| `FollowPath.tracking_allowance` | `0.007 m` | 选择前视点时偏好额外 7 mm 的跟踪空间，提前向窄口中心靠拢。最短前视和已进入该余量范围时仍用原净空，设为 0 可关闭此偏好 |
| `FollowPath.translation_kp / ki / kd` | `4.0 / 0.0 / 0.0` | 平移只启用比例项，前视距离突变时避免微分冲击。速度平滑和制动单独限幅。`enable_rotation=false`，沿用全向平移 |
| `FollowPath.approach_velocity_scaling_dist / min_approach_linear_velocity` | `1.0 m / 0.30 m/s` | 进站减速。局部刹车限速优先，串口不再抬升导航速度 |
| `FollowPath.collision_check_distance / reaction_time / braking_decel` | `1.5 m / 0.20 s / 1.2 m/s²` | 按实测延迟与可保证的减速度调整。减速度不得高估，检查距离至少覆盖 `v × 延迟 + v² / (2 × 减速度)` |
| `velocity_smoother.max_accel / max_decel` | 平移 `+0.8 / −1.2 m/s²` | 与刹车模型和底盘实测能力匹配。控制器与平滑器均为 20 Hz，串口下发 50 Hz |
| `controller_server.failure_tolerance`、`progress_checker.required_movement_radius / movement_time_allowance` | `3 s`、`0.10 m / 25 s` | 控制短时失败和长时间无进展的判断 |

在线调整 `FollowPath` 的平移与旋转 PID 增益会直接更新控制器。新目标会清除前一次的积分和微分历史。Nav2 下发的绝对限速或百分比限速会约束平移速度。要永久保留增益，请写到 [lqy_controller.yaml](src/application/lqy_nav_bringup/config/params/navigation/lqy_controller.yaml) 后重新生成参数。

**0.70 米通道示例**　圆形车体直径 0.60 m，居中每侧有 5 cm，扣除每侧 2 cm 净空后只剩 3 cm。默认直径 0.64 m 时每侧只剩 1 cm。条件为地图有效宽度严格大于 `2 × (外包圆半径 + 净空)`，且有连续可走的中心轨迹。矩形底盘只知道车宽时不能直接把半宽当外包圆半径。当前算法使用外包圆，不能保证长方形车靠固定朝向挤过小于外包圆直径的通道。

全局 A* 同时搜索格心和格线。5 cm 原图上按 2.5 cm 间距找车心，墙仍按原始占用格的边界计算。253 禁止车心进入，254、255 和地图外均不可通过。低于 253 的膨胀成本只影响偏好，允许两侧软膨胀带重叠。禁斜穿墙角，不挪动终点，不复用已失效路线。局部控制按圆形车体沿当前速度和前视方向的扫掠范围检查，并按可用距离限制速度。若实测误差超过剩余空间，先调整建图、定位或车速，不应虚填更小车体。

### 13.5 重定位、点云和启动参数

| 第 13.3 节分文件中的节点 | 当前设置与调法 |
| --- | --- |
| `rm071_pgm_initial_pose` | 默认收集 `required_messages=30` 帧，`wait_timeout_sec=15.0`。失败后 `retry_on_failure=true`，间隔 `retry_delay_sec=3.0` 秒重新收集。`yaw_step_deg=3.0` 越小搜索越细、越慢 |
| 二维匹配质量 | `min_vertical_cells=180`，`min_within_20_ratio=0.75`，`max_median_distance=0.10 m`。同一张图复用近邻索引，每轮角度搜索共享地图 FFT，最后用保留约 80% 近邻的二维 ICP 精调 |
| 对称场地 | `reject_ambiguous=true`。两个候选相差至少 `0.50 m` 或 `12°`，命中率差和中位距离差均在 `0.015`、`0.015 m` 内时重新采样。对应 `ambiguity_translation_separation`、`ambiguity_yaw_separation_deg`、`ambiguity_within_ratio_margin`、`ambiguity_median_margin` |
| `small_gicp_relocalization` | `registration_period_ms=500` 为定时器间隔，实际还受点数和计算时间影响。`num_threads=4`、`num_neighbors=20`。地图、当前帧、粗配准体素 `global_leaf_size / registered_leaf_size / coarse_leaf_size` 为 `0.10 / 0.075 / 0.25 m`，增大体素会减少点数，可能损失窄墙细节 |
| 三维全局搜索 | `global_search_voxel_resolution=0.30`、`global_search_xy_resolution=0.60`、`global_search_yaw_resolution_rad=0.3926991`。每个角度预计算点坐标索引，保留 `global_search_top_candidates=24` 个种子、`coarse_refine_hypotheses=6` 个精配准假设。`global_search_max_source_points=1200` 为打分采样上限 |
| 点数与质量 | `max_accumulated_points=120000`、`max_accumulation_time_sec=2.0`，初始下采样需 `global_search_min_source_points=800`。初始共识 `relocalization_consensus_required=3`，`relocalization_consensus_min_inlier_ratio=0.88`，`relocalization_consensus_max_mean_error=0.08`。连续跟踪 `min_source_points=120`、`min_inlier_ratio=0.28`、`max_mean_error=0.20`。先查地图是否配套、点数和外参，再调整阈值 |

`enable_pgm_initial_pose:=False` 时需要在 RViz 手动给出实际初始位姿。下位机编号从 `nav_command_topic:=/app/nav_command` 接入。保持 `mcu_serial_read_mode:=line mcu_line_numeric_mode:=command`，现有二进制状态模式不会下发编号目标。串口速度超时默认 0.5 s，断线重试间隔 1 s，在 `lqy_serial_bridge.py` 的 `cmd_vel_timeout_sec / reconnect_interval_sec` 声明处修改。

可选的 [systemd 模板](deploy/systemd/lqy_navigation.service) 只启动监听，不预设目标。使用前按机器修改 `User/Group`、工程路径、`HOME`、`ROS_DOMAIN_ID`、串口及显示会话的环境变量。启动前的 [检查脚本](deploy/systemd/lqy_boot_check.sh) 默认等待最多 `SENTRY_BOOT_WAIT_SEC=90` 秒。无桌面模式在服务的 `[Service]` 下加 `Environment=SENTRY_USE_RVIZ=False` 即可跳过显示检查。串口由其他进程管理时加 `Environment=SENTRY_ENABLE_MCU_SERIAL=False`，此时不等待串口。可以保留 `ExecStartPre`。仓库不会自动安装该服务。

新版删除了没有参与决策的 `coarse_direct_*` 四项以及 `coarse_max_translation_jump`、`coarse_max_yaw_jump_rad`。全局搜索通过初始多帧确认决定是否接受定位，连续跟踪的跳变限制仍由 `max_translation_jump` 和 `max_yaw_jump_rad` 控制。

`Rejected` 日志会标出初始定位、跟踪或恢复阶段，并给出首个不通过的指标。`low_inlier_ratio` 和 `high_mean_error` 分别对应内点比例过低和平均误差过高，`translation_jump` 和 `yaw_jump` 表示位移或航向跳变超限，`not_converged` 和 `non_finite_result` 表示配准未收敛或数值异常。

## 14. 运行状态检查与故障排查

以下检查在另一个已加载 ROS/工作区环境的终端执行。实车使用相同的 `ROS_DOMAIN_ID`；仿真默认在命令前加 `ROS_DOMAIN_ID=71`。频率监测、持续 echo 和 TF 监测使用检查终端的 `Ctrl+C` 结束，不会停止原启动终端。

### 14.1 节点、雷达和建图数据

```bash
ros2 node list
ros2 topic list -t
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /registered_scan
ros2 topic hz /odometry
ros2 topic info /map --verbose
```

频率命令逐条运行和结束。雷达 IMU 和点云有数据后，检查处理后的点云、里程计、地图是否继续更新；不要只看进程名存在就认定传感器正常。不同 DDS/QoS 设置下频率工具测得的值也可能与实际发布频率不同。

### 14.2 TF、定位和 Nav2

```bash
ros2 run tf2_ros tf2_echo base_footprint front_mid360
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map gimbal_yaw_fake
ros2 topic echo /localization_ready --qos-durability transient_local --once
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /controller_server
```

`base_footprint` 是机器人在地面的基准坐标系，`front_mid360` 是雷达坐标系，`gimbal_yaw` 表示当前模型中的机器人朝向，`gimbal_yaw_fake` 是导航使用的虚拟朝向参考系，不是一个需要单独“启动”的硬件节点。它们的关系由机器人描述、传感器里程计和速度变换程序共同维护。

建图模式不使用导航重定位的 `localization_ready`；实车编号导航必须等它有效，Nav2 节点也应进入 `active`。看到 `map` 或 `base_footprint` 暂缺时，先排查雷达/IMU、机器人模型展开和完整 TF 链，不要先改 frame 名称来掩盖缺失链路。

### 14.3 规划路径、速度和串口

```bash
ros2 action list -t
ros2 topic hz /plan
ros2 topic echo /cmd_vel_controller
ros2 topic echo /cmd_vel_nav2_result
ros2 topic echo /cmd_vel
ros2 topic echo /mcu/cmd_vel_effective
```

实车的独立进程模式和组件模式使用相同的速度链路。控制器和恢复动作先发布到 `/cmd_vel_controller`，速度平滑后进入 `/cmd_vel_nav2_result`，坐标转换后输出 `/cmd_vel`。独立的 `/cmd_spin` 接口沿用 `example_interfaces/msg/Float32`。

串口桥仅在串口写入接口报告写满 15 字节后发布 `/mcu/cmd_vel_effective`。该话题表示主机侧完成写入，下位机是否接收、电机是否执行仍需看底盘反馈。

串口占用与内核最近记录：

```bash
fuser -v /dev/serial_port
journalctl -k -n 50 --no-pager
```

设备路径不是默认值时相应替换。关闭了本项目串口桥时，不应期待出现该桥发布的有效速度话题。

### 14.4 常见现象

| 现象 | 检查方法与处理 |
| --- | --- |
| `ROS or workspace setup is missing` | 确认 Humble 已安装、colcon 编译成功，或检查 `SENTRY_ROS_SETUP`、`SENTRY_INSTALL_SETUP` |
| `Permission denied` 无法执行 `.sh` | 在 Ubuntu 项目目录运行 `chmod +x lqy_mapping.sh lqy_navigation.sh lqy_simulation.sh` |
| 建图启动后车不自动走 | 当前就是人工控制建图，自主探索关闭；由实际遥控系统控制移动 |
| 遥控建图被停车速度干扰或串口冲突 | 正常退出后，以 `SENTRY_ENABLE_MCU_SERIAL=False ./lqy_mapping.sh` 重开 |
| 雷达没有点云或 IMU | 检查供电、有线 IPv4、JSON 主机/雷达地址、UDP 端口和话题发布者 |
| 已有地图但提示无有效地图 | 使用 `lqy_map_manifest.py select` 查看原因；检查 PGM/YAML/PCD、记录路径和 `SENTRY_MAP_ROOT` |
| 保存后仍加载旧图 | 新一次保存可能未通过校验；查看退出日志和 `latest.json`，不要只看目录时间 |
| 地图文件修改后拒绝加载 | 核对文件是否仍配套，再用 `record` 重新登记；不要直接篡改校验值 |
| 收到指令仍空闲 | 核对 `/app/nav_command`、行尾 LF、`mcu_line_numeric_mode`，确认串口与监听节点已启动 |
| `missing_home` | 按第 9 节给旧地图补录建图起点，或直接为 0 号填固定坐标 |
| `Insufficient clearance` 或 `No connected route` | 检查目标是否落墙、车心是否在未知区、两张代价地图的净空和车体半径，确认原图通道宽度 |
| 初始定位超时 | `No point clouds` 表示没收到点云，`usable` 表示可用帧数不足，`no subscriber` 表示初始位姿接收端还未连接 |
| 重定位正在等待多帧确认 | 本帧候选已进入确认流程，等待后续匹配结果。若出现拒绝日志，再看该条日志中给出的拒绝原因 |
| 编号任务一直等待 | 检查点云、`localization_ready`、Nav2 生命周期与新鲜 TF；必要时在 RViz 指定实际初始位姿 |
| 规划了路线但没有运动 | 沿速度话题逐段检查，再检查串口、最低有效速度、底盘状态及定位是否暂停 |
| 点云与地图歪斜或相差 180° | 核对使用的配套地图、雷达外参和初始位姿；在 RViz 确认实际位置与朝向后重新给初始位姿 |
| 仿真看不到机器人或没有 TF | 先用 `2D Pose Estimate` 放置虚拟机器人，确认 RViz 与检查终端都在仿真域 |
| 仿真提示 ROS 域相同 | 检查当前 `ROS_DOMAIN_ID`，让 `SENTRY_SIM_DOMAIN_ID` 选择另一个域 |
| 提示另一个会话正在运行 | 按第 12 节定位并正常结束旧会话，等保存和锁释放，不删除锁文件强行绕过 |
| 只关 RViz 后车还在执行任务 | RViz 是显示和交互客户端，使用第 12 节的整套退出方式 |

## 15. 代码结构与测试

### 15.1 主要文件

`src/` 按功能划分为七个目录。用 `colcon list --base-paths src` 可以查看工作区中的 ROS 包及其位置。

| 目录 | 查找内容 |
| --- | --- |
| [application/](src/application/) | 启动、参数装配、编号任务、串口桥、地图记录 |
| [navigation/](src/navigation/) | 全局规划、代价地图插件、恢复行为、全向 PID 跟踪 |
| [localization/](src/localization/) | Point-LIO、里程计接口、small_gicp 点云重定位 |
| [perception/](src/perception/) | Livox 驱动、点云转扫描、地形与障碍提取 |
| [mapping/](src/mapping/) | 自主探索包及消息定义。人工建图入口与地图管理见 [tools/mapping/](tools/mapping/) |
| [robot/](src/robot/) | 车体模型、速度变换、仿真模型资源和格式转换 |
| [simulation/](src/simulation/) | Nav2 回环运动仿真器 |

**从下位机指令追到运动控制**时，依次查看 [串口接收](src/application/lqy_sentry_nav/scripts/io/lqy_serial_bridge.py)、[编号与坐标](config/lqy_targets.yaml)、[目标切换](src/application/lqy_sentry_nav/scripts/navigation/lqy_command_router.py)、[规划插件](src/navigation/lqy_nav2_plugins/) 和 [全向控制器](src/navigation/lqy_omni_pid_pursuit_controller/)。节点源码在 [scripts/](src/application/lqy_sentry_nav/scripts/) 下分为 `io/`、`navigation/`、`mapping/` 和 `simulation/`。安装后仍在 `lib/lqy_sentry_nav/` 下按可执行文件名启动。

#### 文件命名

自有文件采用 `lqy_功能名`，功能名用小写英文和下划线。按功能查找时，可以从同名配置和启动文件开始，例如 `lqy_simulation.sh`、`lqy_simulation.launch.py`、`lqy_simulation.yaml` 和 `lqy_simulation.rviz`。

| 文件类型 | 示例 |
| --- | --- |
| 命令入口和 ROS 启动文件 | `lqy_navigation.sh`、`lqy_hardware.launch.py` |
| Python 节点和工具 | `lqy_command_router.py`、`lqy_map_manifest.py` |
| C++ 源文件和同名头文件 | `lqy_pid.cpp`、`lqy_pid.hpp` |
| 参数和行为树 | `lqy_planner.yaml`、`lqy_single_goal.xml` |
| 自动化测试 | `test_lqy_command_router.py`、`test_lqy_clearance_grid.cpp` |

ROS 节点名称与文件名分别管理。例如，`lqy_initial_pose.py` 仍以 `rm071_pgm_initial_pose` 运行，YAML 顶层键与节点名一致。`package.xml`、`CMakeLists.txt` 等构建入口、自动生成的 `nav2_params.yaml`、地图数据和外部依赖继续使用原有名称。

#### 常用路径

| 路径 | 用途 |
| --- | --- |
| `lqy_mapping.sh` | 人工控制建图入口、会话锁和本次地图路径 |
| `lqy_navigation.sh` | 自动选图并执行编号实车导航 |
| `lqy_simulation.sh` | 自动选图并启动独立域的导航仿真 |
| `config/lqy_targets.yaml` | 编号与目标的对应表 |
| `src/navigation/lqy_nav2_plugins/include/lqy_nav2_plugins/planners/lqy_clearance_grid.hpp` | 半格 A*、圆形扫掠检查和制动限速 |
| `src/navigation/lqy_omni_pid_pursuit_controller/src/lqy_omni_pid_pursuit_controller.cpp` | 全向跟踪、弯道前视与限速 |
| `tools/runtime/lqy_session.sh` | 三种入口共用的环境加载和会话锁，实车与仿真还共用选图及参数检查 |
| `tools/mapping/lqy_mapping_check.py` | 建图安装环境预检查 |
| `tools/mapping/lqy_mapping_session.py` | 管理建图子进程、转发正常停止信号、等待保存 |
| `tools/mapping/lqy_map_manifest.py` | 校验、登记和选择成套地图 |
| `src/application/lqy_nav_bringup/launch/` | 实车与仿真启动文件 |
| `src/application/lqy_nav_bringup/config/params/` | 建图、重定位和导航的参数源文件，见第 13.3 节 |
| `src/application/lqy_nav_bringup/config/simulation/lqy_simulation.yaml` | 仿真覆盖参数 |
| `src/application/lqy_sentry_nav/scripts/` | 地图记录、编号任务、串口桥、初始位姿等辅助程序 |
| `src/localization/small_gicp_relocalization/` | 修改后的重定位程序 |
| `third_party/small_gicp/` | 固定版本的配准库，由重定位包一起编译 |
| `src/simulation/nav2_loopback_sim/` | Nav2 运动学仿真器的 Humble 适配版本 |
| `src/robot/lqy_robot_description/` | 机器人与雷达安装模型 |
| [deploy/systemd/](deploy/systemd/) | 自启服务模板和设备预检查脚本 |
| [tests/python/](tests/python/) | Python 单元测试和 Shell 入口测试 |
| [tests/cpp/](tests/cpp/) | 不依赖 ROS 的 C++ 算法及运动测试 |
| [tests/ros/](tests/ros/) | 需要 ROS 环境的雷达坐标变换和地图读写测试 |

### 15.2 离线回归测试

在已安装 NumPy、SciPy、OpenCV、PyYAML 的环境中运行：

```bash
cd ~/sentry_nav_071
python3 -m unittest discover -s tests -p 'test_*.py' -v
```

检查范围包括包名和插件注册、launch 配置、地图保存与校验、入口参数、指令切换与取消、短写处理、定位超时诊断、重定位几何和仿真运动/扫描。Linux 下还会运行 Bash 与停止信号相关测试；Windows 下的部分检查会因平台不支持而跳过。

不依赖 ROS 的 C++17 测试可以单独编译。它们覆盖 0.70 m 通道、偏置入口、直角弯、过窄拒绝、障碍变化后的重规划、刹车函数和三维占用打分。

```bash
g++ -std=c++17 -O2 -Isrc/navigation/lqy_nav2_plugins/include \
  tests/cpp/test_lqy_clearance_grid.cpp -o /tmp/sentry_clearance && /tmp/sentry_clearance
g++ -std=c++17 -O2 -Isrc/localization/small_gicp_relocalization/include \
  tests/cpp/test_lqy_occupancy_search.cpp -o /tmp/sentry_search && /tmp/sentry_search
g++ -std=c++17 -O2 -Isrc/navigation/lqy_nav2_plugins/include \
  -Isrc/navigation/lqy_omni_pid_pursuit_controller/include \
  tests/cpp/test_lqy_narrow_motion.cpp src/navigation/lqy_omni_pid_pursuit_controller/src/lqy_pid.cpp \
  -o /tmp/sentry_motion && /tmp/sentry_motion
```

`test_lqy_narrow_motion.cpp` 使用理想定位和简化的 20 Hz 全向运动模型，测试两种外包圆直径、直道和直角弯、五个入口横向偏移。它调用实际规划、扫掠、前视点可达性和 PID 代码，不含实车打滑、定位噪声与 ROS 调度延迟。

第 5 节编译完成后，运行 ROS 插件测试和第 10 节仿真，最后再核验现场定位和停车距离。

```bash
colcon test --base-paths src --packages-select lqy_nav2_plugins \
  --ctest-args -R 'test_(intensity_voxel_layer|inflation_escape_planner)' --output-on-failure
colcon test-result --verbose
```

### 15.3 范围、固定依赖与第三方许可

项目保留 Livox、Point-LIO、SLAM Toolbox、Nav2、全向控制、串口速度桥和修改后的重定位；云端、MQTT、摄像头、图像识别、视频流和 UWB 跟随不在这个比赛用工作区内。探索源码作为依赖保留，建图入口与 launch 的默认开关均关闭。

`third_party/small_gicp/` 固定于原 MiniPC 使用的版本 `78f2e7a221720625eb95271ad9da21a04fb77f86`。仿真器来自 Nav2 `1.3.14`，上游提交 `58e4019eb149ed4387938d9cd13f38659b86f754`，来源与本地适配见 [仿真包说明](src/simulation/nav2_loopback_sim/README.md)。

代码和资源的许可文件包括 [导航代码许可](licenses/sentry_nav/LICENSE)、[探索代码许可](src/mapping/m-explore/LICENSE)、[仿真代码许可](src/simulation/nav2_loopback_sim/LICENSE) 和 [small_gicp 许可](third_party/small_gicp/LICENSE)。

首次上车仍需逐项验证速度方向、串口超时停车、外参、足迹、制动距离、避障和重定位。软件检查或仿真通过不等于比赛场地的实车验证，实际底盘调试需保留独立可用的急停。
