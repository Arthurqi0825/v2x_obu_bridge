# v2x_obu_bridge

[![ROS1 Melodic / Noetic CI](https://github.com/Arthurqi0825/v2x_obu_bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/Arthurqi0825/v2x_obu_bridge/actions/workflows/ci.yml)

面向 ROS1 的双向 UDP V2X bridge，提供 C++11 和 Python 两种实现。它将车辆
位置状态和 GNSS 原始观测通过 OBU/RSU 透明传输链路发送到其他设备，并在接收端
恢复成 ROS 消息。

支持 ROS Melodic/Noetic、C++11、Python 2.7/3，无第三方 Python 依赖。默认使用
C++ 节点，默认配置适配 CB-LS20 类 OBU 的 UDP `7201/7202` 透明传输方式。

> ROS Melodic 与 Noetic 均已停止官方维护，其中 Noetic 于 2025-05-31 EOL。
> ROS 官方说明 EOL 后二进制包仍会保留，但不再提供新功能、安全更新或修复。
> 本仓库继续验证这两种实机环境；生产设备应使用隔离网络、固定系统镜像并保存
> 安装包或容器镜像。参见
> [ROS 1 EOL 说明](https://www.ros.org/blog/noetic-eol/)。

## 支持环境

| ROS | 推荐系统 | Python | bridge CI | 适用场景 |
|---|---|---:|---|---|
| Melodic | Ubuntu 18.04 Bionic | 2.7 | C++11 + Python 2 + `catkin_make` | 既有 ROS1 设备 |
| Noetic | Ubuntu 20.04 Focal | 3.x | C++11 + Python 3 + `catkin_make` | 推荐的新部署基线 |

- 两种 ROS 环境使用同一套消息定义和 V2XC v5 线协议，可进行
  `Melodic ↔ Noetic` 跨设备通信。
- 不建议让两种发行版共用一个 ROS Master。每台设备运行自己的 ROS 环境，
  由本 bridge 通过 UDP 交换数据。
- GitHub Actions 在 `amd64` 官方 ROS 镜像上验证。代码不依赖特定 CPU 指令，
  但 `arm64` 实机仍应执行本文的部署后检查。
- ROS 官方最终镜像使用冻结的软件源快照，可参考
  [`ros:melodic-ros-core-bionic`](https://hub.docker.com/_/ros) 和
  [`ros:noetic-ros-core-focal`](https://hub.docker.com/_/ros)。

## 系统结构

```text
GNSS receiver
  └─ ublox_driver
      ├─ /ublox_driver/receiver_pvt ── receiver_pvt_adapter ─┐
      ├─ /ublox_driver/range_meas ─── gnss_comm_adapter ─────┤
      └─ ephem/glo_ephem/iono/PPS ─── serialized adapter ────┤
                                                            ▼
                                         /v2x/tx/* → C++/Python UDP bridge
                                                            │
Host A (Melodic/Noetic) ── UDP 7201 ── OBU/RSU/PC5 ── UDP 7202 ── Host B
                                                            │
                                                            ▼
                                              UDP bridge → /v2x/rx/*
```

bridge 只负责 ROS 消息与 UDP 线协议之间的转换。OBU 可以是透明传输设备，也可在
无 OBU 时把 `obu_ip` 指向另一台主机，先完成局域网直连测试。

## 功能

- 双向发送/接收 LLA、ENU 速度和姿态四元数。
- 双向发送/接收 GNSS 原始观测：GNSS week/TOW、卫星号、频率、CN0、伪距、
  载波相位、多普勒和跟踪状态。
- 透明转发 GNSS 星历、GLONASS 星历、电离层参数、PPS 时间等可选 ROS 类型。
- 支持 UDP 分片、乱序重组、CRC32、TTL 和最大报文限制。
- 每条消息携带发送时间，接收端补充接收时间并发布延迟结果。
- 稳定设备 UID、启动 session 和消息去重窗口避免 ID 与重复报文问题。
- C++ 与 Python 实现共享 V2XC v5 协议，可混合部署和逐步迁移。
- 不修改配置即可启动；也可用 YAML 或 launch 参数覆盖网络和话题。
- 提供 `ublox_driver` 的 `receiver_pvt` 与 `range_meas` 适配器。

## 消息与话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 发送 | `/v2x/tx/position` | `v2x_obu_bridge/V2XPosition` |
| 接收 | `/v2x/rx/position` | `v2x_obu_bridge/V2XPosition` |
| 发送 | `/v2x/tx/gnss_raw` | `v2x_obu_bridge/V2XGnssRaw` |
| 接收 | `/v2x/rx/gnss_raw` | `v2x_obu_bridge/V2XGnssRaw` |
| 发送 | `/v2x/tx/serialized_ros` | `v2x_obu_bridge/V2XSerializedRos` |
| 接收 | `/v2x/rx/serialized_ros` | `v2x_obu_bridge/V2XSerializedRos` |
| 发送/接收调试 | `/v2x/{tx,rx}/raw` | `v2x_obu_bridge/V2XFrame` |
| 时延 | `/v2x/latency` | `v2x_obu_bridge/V2XLatency` |
| 本机时间同步状态 | `/v2x/time_sync_status` | `v2x_obu_bridge/V2XTimeSyncStatus` |
| 身份状态 | `/v2x/identity_status` | `std_msgs/String` |

`V2XPosition` 复用标准 ROS 类型：

- LLA：`sensor_msgs/NavSatFix`
- 速度：`geometry_msgs/Vector3`
- 姿态：`geometry_msgs/Quaternion`，顺序为 `x, y, z, w`
- PVT 质量：GNSS week/TOW、fix、差分/RTK 状态、卫星数、MSL 高度、PDOP 和速度精度

默认示例使用 ENU：`x=east, y=north, z=up`。

## C++ 与 Python 实现

| 实现 | 可执行文件 | 推荐用途 |
|---|---|---|
| C++11（默认） | `obu_udp_bridge_cpp` | 实机、长期运行、低资源平台 |
| Python 2/3 | `obu_udp_bridge.py` | 调试、协议阅读、快速修改 |

两个节点读取相同 YAML、使用相同话题和 V2XC v5 字节格式，支持：

- C++ 发送、Python 接收；
- Python 发送、C++ 接收；
- Melodic C++ 与 Noetic C++/Python 混合通信。

默认启动 C++：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch
```

显式选择实现：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch implementation:=cpp
roslaunch v2x_obu_bridge obu_bridge.launch implementation:=python

# 等价的固定 launch
roslaunch v2x_obu_bridge obu_bridge_cpp.launch
roslaunch v2x_obu_bridge obu_bridge_python.launch
```

同一设备不要同时启动两种实现监听同一个 `local_rx_port`。

## 五分钟快速启动

已有 ROS Melodic 或 Noetic 的设备可以直接执行：

```bash
mkdir -p ~/v2x_ws/src
cd ~/v2x_ws/src
git clone https://github.com/Arthurqi0825/v2x_obu_bridge.git
./v2x_obu_bridge/scripts/fetch_gnss_dependencies.sh  # 使用 u-blox 时
cd ..
source /opt/ros/$ROS_DISTRO/setup.bash
catkin_make
source devel/setup.bash
roslaunch v2x_obu_bridge obu_bridge.launch
```

如果只传输已有的 `/v2x/tx/*` 消息，不接入 `ublox_driver`，可以跳过
`fetch_gnss_dependencies.sh`。

当前 `config/default.yaml` 选择 `vehicle-b`，另外两台车只需切换相邻注释行：

```text
OBU:        192.168.1.101:7201
本机监听:   0.0.0.0:7202
device_id: vehicle-b
device_uid: SHA256(machine-id + MAC) 的前 128 位
```

`device_uid` 保持为空即可自动生成，不需要手写 32 位值。

`fetch_gnss_dependencies.sh` 会把经过本项目验证的 `gnss_comm` 和
`ublox_driver` 固定版本克隆到同一 `src/` 目录。已有仓库不会被覆盖。使用
`vcstool` 时也可执行：

```bash
vcs import . < v2x_obu_bridge/dependencies.repos
```

如需覆盖参数，复制 `config/default.yaml`，或直接设置私有参数。

## Receiver PVT 实机快速启动

`fetch_gnss_dependencies.sh` 只负责下载固定版本的 `gnss_comm` 和
`ublox_driver`，不会自动启动驱动。完成 `catkin_make` 后，两台车都按以下顺序
启动。

终端 1，单独运行现有 u-blox F9P 驱动：

```bash
source ~/v2x_ws/devel/setup.bash
roslaunch ublox_driver ublox_driver.launch
```

先确认真实 PVT 已发布：

```bash
rostopic hz /ublox_driver/receiver_pvt
rostopic echo -n 1 /ublox_driver/receiver_pvt
```

终端 2，再运行 PVT 适配与 OBU bridge：

```bash
source ~/v2x_ws/devel/setup.bash
roslaunch v2x_obu_bridge receiver_pvt_example.launch
```

该 launch 已包含：

- `receiver_pvt_adapter.py`：`receiver_pvt` → `/v2x/tx/position`；
- C++ OBU bridge；
- GNSS raw 和星历适配器；
- 接收显示节点；
- `/v2x/time_sync_status` 时间同步监控节点。

不要再同时启动 `obu_bridge.launch`，否则两个 bridge 会争用 UDP `7202`。

逐级检查：

```bash
rostopic hz /ublox_driver/receiver_pvt
rostopic hz /v2x/tx/position
rostopic echo /v2x/rx/position
rostopic echo /v2x/latency
```

如果希望把 chrony 状态同时写入 workspace：

```bash
roslaunch v2x_obu_bridge receiver_pvt_example.launch \
  time_sync_log_dir:=$HOME/v2x_ws/log/time_sync
```

## 实机部署

### 1. 部署前检查

每台设备应满足：

```bash
echo "$ROS_DISTRO"                         # melodic 或 noetic
test -f /opt/ros/$ROS_DISTRO/setup.bash
ip -br address
date --iso-8601=ns
```

建议在安装前记录：

- 上位机 IP、OBU 管理 IP、发送端口和接收端口；
- GNSS 串口设备名与波特率；
- 设备用途和主机名；
- 系统时间同步来源；
- CPU 架构和 Ubuntu/ROS 镜像版本。

不要在同一 shell 中交替 source Melodic 和 Noetic。执行过错误环境时，打开新终端
再继续。

### 2. 安装 ROS 依赖（Melodic/Noetic 通用）

先设置本机实际发行版：

```bash
# 二选一
export ROS_DISTRO=melodic
# export ROS_DISTRO=noetic

source /opt/ros/$ROS_DISTRO/setup.bash
```

使用 `ros-${ROS_DISTRO}-*` 统一安装 ROS 包；只有 rosdep/vcstool 的 Python 包名
随发行版变化：

```bash
if [ "$ROS_DISTRO" = "noetic" ]; then
  ROS_PYTHON_PACKAGES="python3-rosdep python3-vcstool"
else
  ROS_PYTHON_PACKAGES="python-rosdep python-vcstool"
fi

sudo apt-get update
sudo apt-get install -y \
  build-essential git chrony linuxptp ethtool tcpdump \
  libboost-all-dev libeigen3-dev libgoogle-glog-dev libssl-dev \
  $ROS_PYTHON_PACKAGES \
  ros-${ROS_DISTRO}-catkin \
  ros-${ROS_DISTRO}-geometry-msgs \
  ros-${ROS_DISTRO}-nav-msgs \
  ros-${ROS_DISTRO}-rosbag \
  ros-${ROS_DISTRO}-roscpp \
  ros-${ROS_DISTRO}-rospy \
  ros-${ROS_DISTRO}-roslib \
  ros-${ROS_DISTRO}-sensor-msgs \
  ros-${ROS_DISTRO}-std-msgs
```

验证：

```bash
rosversion -d
test "$(rosversion -d)" = "$ROS_DISTRO"
```

Noetic 使用 Python 3，Melodic 使用 Python 2.7。脚本均通过 catkin 的
`rosrun/roslaunch` 启动，不要手动更换解释器。

### 3. 创建工作空间并安装源码

两种发行版执行相同命令：

```bash
mkdir -p ~/v2x_ws/src
cd ~/v2x_ws/src
git clone https://github.com/Arthurqi0825/v2x_obu_bridge.git

# 只有接入 HKUST u-blox 驱动时需要：
./v2x_obu_bridge/scripts/fetch_gnss_dependencies.sh
```

脚本会固定 `gnss_comm` 和 `ublox_driver` 的已验证 revision。已有同名 Git 仓库时
只报告版本，不覆盖用户内容。

初始化 rosdep 的设备可跳过前两行。由于两种 ROS 均已 EOL，更新索引时包含 EOL
发行版：

```bash
sudo rosdep init
rosdep update --include-eol-distros
cd ~/v2x_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro "$ROS_DISTRO"
```

`gnss_comm` 的原始 `package.xml` 未完整声明 Eigen 与 glog，因此前面的
`libeigen3-dev` 和 `libgoogle-glog-dev` 仍需显式安装。

### 4. 编译与环境持久化

```bash
cd ~/v2x_ws
source /opt/ros/$ROS_DISTRO/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source ~/v2x_ws/devel/setup.bash

rospack find v2x_obu_bridge
rosmsg show v2x_obu_bridge/V2XPosition
```

在 `~/.bashrc` 中将第一行设置为本机实际发行版：

```bash
V2X_ROS_DISTRO=noetic  # Melodic 设备改为 melodic
source /opt/ros/${V2X_ROS_DISTRO}/setup.bash
source ~/v2x_ws/devel/setup.bash
```

同一 shell 不要同时 source 两种 ROS 发行版。

### 5. 首次无 GNSS 启动

先只启动 bridge，排除 u-blox 与串口因素：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch
```

另一个终端检查：

```bash
rostopic echo -n 1 /v2x/identity_status
rosnode info /obu_udp_bridge
ss -lunp | grep ':7202'
```

期望身份状态以 `READY` 开头，UDP socket 监听 `0.0.0.0:7202`。
C++ 默认节点还会报告 `implementation=cpp`。

## OBU 配置

### bridge 参数

默认参数位于 `config/default.yaml`。生产环境建议复制一份设备配置，不直接修改
默认文件：

```bash
cp ~/v2x_ws/src/v2x_obu_bridge/config/default.yaml \
   ~/v2x_ws/src/v2x_obu_bridge/config/vehicle_a.yaml
```

主要参数：

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `device_id` | `vehicle-b` | 三车部署时选择配置中的 `vehicle-a/b/c` |
| `device_uid` | 空 | 空值由 machine-id 和 MAC 派生；也可填写 32 位十六进制 |
| `obu_ip` | `192.168.1.101` | bridge 发送 UDP 的目标 IP |
| `obu_tx_port` | `7201` | OBU 接收上位机数据的端口 |
| `local_bind_ip` | `0.0.0.0` | 本机监听地址 |
| `local_rx_port` | `7202` | 本机接收 OBU 数据的端口 |
| `udp_broadcast` | `false` | 目标为广播地址时设为 `true` |
| `max_datagram_bytes` | `1200` | 单个 UDP 数据报上限，超过后自动分片 |
| `max_message_bytes` | `1048576` | 完整消息上限 |
| `reassembly_timeout_sec` | `2.0` | 分片重组超时 |
| `duplicate_window_sec` | `30.0` | 重复消息保留时间 |
| `duplicate_cache_size` | `4096` | 去重缓存条目上限 |
| `reject_identity_conflicts` | `true` | 检测到设备身份冲突时拒绝数据 |

加载自定义配置：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch \
  config:=$HOME/v2x_ws/src/v2x_obu_bridge/config/vehicle_a.yaml
```

也可以不创建文件，直接覆盖单个私有参数：

```bash
rosrun v2x_obu_bridge obu_udp_bridge_cpp \
  _obu_ip:=192.168.1.101 \
  _obu_tx_port:=7201 \
  _local_rx_port:=7202
```

### OBU 透明传输

OBU 侧参考值：

```text
pc5_data_proxy_enable=1
wms_dsmp_enable=0
sps_service_id=111
tx_ip_addr=<运行 bridge 的上位机 IP>
tx_port=7202
```

OBU 接收上位机数据的端口为 `7201`。两端设备都启动本 bridge 后，发送与接收
话题即可双向交互。

上位机网卡需与 OBU 位于同一子网，例如：

```bash
sudo ip address add 192.168.1.10/24 dev eth0
sudo ip link set eth0 up
ping -c 3 192.168.1.101
```

持久 IP 应使用设备上的 NetworkManager、netplan 或 ifupdown 配置；上面的
`ip address add` 只用于临时调试。

如果启用了 UFW，放行接收端口：

```bash
sudo ufw allow 7202/udp
sudo ufw status
```

检查线上的 UDP：

```bash
sudo tcpdump -ni eth0 'udp port 7201 or udp port 7202'
ss -lunp | grep ':7202'
```

### 无 OBU 的双机直连测试

局域网中 Host A 为 `192.168.10.11`，Host B 为 `192.168.10.12` 时，两端都监听
`7202`，发送目标设置为对端的 `7202`：

Host A：

```bash
rosrun v2x_obu_bridge obu_udp_bridge_cpp \
  _device_id:=vehicle_a \
  _obu_ip:=192.168.10.12 \
  _obu_tx_port:=7202 \
  _local_rx_port:=7202
```

Host B：

```bash
rosrun v2x_obu_bridge obu_udp_bridge_cpp \
  _device_id:=vehicle_b \
  _obu_ip:=192.168.10.11 \
  _obu_tx_port:=7202 \
  _local_rx_port:=7202
```

注意：直连时 `obu_tx_port` 必须等于对端的 `local_rx_port`。使用真实 OBU 时则
恢复 OBU 规定的 `7201 → 7202` 配置。

## 避免重复 ID 和重复消息

Swarm-LIO2 的 UDP bridge 从本机 IP 最后一段生成无人机 ID，并用 bridge 启动时间
区分重启会话。本项目沿用“稳定身份 + 启动会话”的思路，但不依赖 IP：

```text
device_id   人可读名称，默认 `<主机名>-<UID 前 8 位>`
device_uid  128 位稳定设备主键，默认由 machine-id 和 MAC 派生
session_id  bridge 每次启动生成的随机 64 位会话号
message_id  从随机 32 位初值递增
```

接收端以 `(device_uid, session_id, message_id, type)` 作为消息主键，并维护
30 秒/4096 条的去重窗口。它还会拒绝以下冲突：

- 同一 `device_id` 同时对应不同 `device_uid`；
- 同一 `device_uid` 同时使用不同名称；
- 同一 `device_uid` 在超时时间内出现两个活动 session；
- bridge 收到自己的环回数据。

需要显式分配 UID 时，可执行 `uuidgen`，移除连字符后写入 YAML。不要在多台设备
上复制相同的 `device_uid`。

批量复制系统镜像时，必须在设备配置阶段生成唯一 machine-id/MAC，或为每台设备
显式分配 `device_uid`；否则镜像克隆可能导致稳定 UID 相同。

## u-blox 实机准备

HKUST `ublox_driver` 需要接收机输出至少以下 UBX 消息：

- `UBX-NAV-PVT`：位置、速度、定位状态；
- `UBX-RXM-RAWX`：原始伪距、载波、多普勒观测；
- `UBX-RXM-SFRBX`：广播星历子帧。

可使用 u-center 和 `ublox_driver/config/ucenter_config_f9p_gvins.txt` 配置
ZED-F9P。连接 Linux 主机后确认串口：

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
sudo usermod -aG dialout "$USER"
```

加入 `dialout` 后必须注销并重新登录。生产设备建议用 udev 规则创建稳定名称
（例如 `/dev/ublox_f9p`），避免 USB 枚举顺序变化。

编辑 `~/v2x_ws/src/ublox_driver/config/driver_config.yaml`：

```yaml
online: 1
to_ros: 1
input_serial_port: /dev/ttyACM0
serial_baud_rate: 460800
```

串口名称和波特率必须与接收机实际设置一致。启动驱动后先验证源话题，再启动
bridge 适配器：

```bash
roslaunch ublox_driver ublox_driver.launch

rostopic hz /ublox_driver/receiver_pvt
rostopic hz /ublox_driver/range_meas
rostopic echo -n 1 /ublox_driver/receiver_pvt
```

没有卫星信号、接收机未启用相应 UBX 消息或串口权限不足时，部分话题不会发布。

推荐按照前面的 Receiver PVT 快速启动分两个终端运行。若不需要独立管理
`ublox_driver`，也可用一个 launch 启动驱动和整个 V2X 链路：

```bash
roslaunch v2x_obu_bridge ublox_v2x_system.launch \
  ublox_config:=$HOME/v2x_ws/src/ublox_driver/config/driver_config.yaml \
  bridge_config:=$HOME/v2x_ws/src/v2x_obu_bridge/config/vehicle_a.yaml
```

## u-blox PVT 位置样例

依赖：

- [HKUST-Aerial-Robotics/gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm)
- [HKUST-Aerial-Robotics/ublox_driver](https://github.com/HKUST-Aerial-Robotics/ublox_driver)

### 无接收机手动发布真实 PVT 消息

[`sample/`](sample/) 提供完整的 OBU 实机验证样例。它不是发布一个字段相似的自定义
消息，而是直接创建 `gnss_comm/GnssPVTSolnMsg`；这正是 `ublox_driver` 发布
`/ublox_driver/receiver_pvt` 时使用的真实 ROS 类型。

先编辑：

```text
sample/config/manual_receiver_pvt.yaml
```

然后一条命令启动手动 PVT 发布器、PVT→`V2XPosition` 适配器和 C++ OBU bridge：

```bash
roslaunch v2x_obu_bridge receiver_pvt_obu_sample.launch
```

数据路径：

```text
manual GnssPVTSolnMsg
  → /ublox_driver/receiver_pvt
  → receiver_pvt_adapter
  → /v2x/tx/position
  → OBU 192.168.1.101:7201
```

运行期间也可以立即修改下一帧：

```bash
rosparam set /manual_receiver_pvt/message/latitude 31.2305
rosparam set /manual_receiver_pvt/message/vel_e 8.0
rosparam set /manual_receiver_pvt/message/carr_soln 1
```

对端启动普通 bridge 并检查：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch
rostopic echo /v2x/rx/position
rostopic echo /v2x/latency
```

同一个 launch 可切换到物理 u-blox，转换和 OBU 发送链路不变：

```bash
roslaunch v2x_obu_bridge receiver_pvt_obu_sample.launch \
  manual_pvt:=false \
  ublox_config:=$(rospack find ublox_driver)/config/driver_config.yaml
```

参数字段、OBU 配置、发送/接收验收和故障定位见
[`sample/README.md`](sample/README.md)。

`receiver_pvt_adapter.py` 订阅
`/ublox_driver/receiver_pvt` (`gnss_comm/GnssPVTSolnMsg`)：

- `latitude/longitude/altitude` → `NavSatFix`
- NED `vel_n/vel_e/vel_d` → ENU `velocity`
- 水平速度方向 → course-over-ground 四元数
- `time/fix_type/diff_soln/carr_soln/num_sv/height_msl/p_dop/vel_acc` 原样保留

注意：UBX-NAV-PVT 没有车体姿态，因此样例四元数表示地面航向，不是完整 IMU
姿态。低于 `~min_course_speed_mps` 时使用单位四元数。

启动：

```bash
# 终端 1：u-blox 驱动
roslaunch ublox_driver ublox_driver.launch

# 终端 2：bridge、PVT、原始观测、辅助 GNSS 适配器和接收示例
roslaunch v2x_obu_bridge receiver_pvt_example.launch
```

也可分别运行：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch
rosrun v2x_obu_bridge receiver_pvt_adapter.py
rosrun v2x_obu_bridge example_cluster_subscriber.py
```

## u-blox GNSS 原始观测

`gnss_comm_adapter.py` 订阅 `/ublox_driver/range_meas`
(`gnss_comm/GnssMeasMsg`)，转换并发送 `V2XGnssRaw`：

```bash
rosrun v2x_obu_bridge gnss_comm_adapter.py
rostopic echo /v2x/rx/gnss_raw
```

消息结构参考 `gnss_comm/GnssTimeMsg`、`GnssObsMsg` 和 `GnssMeasMsg`。核心
bridge 进程不会导入 `gnss_comm`；只有启动 u-blox 适配器或 sample 时才会加载
这些消息定义。

接收端如只运行核心 bridge 并使用自有的 `V2XGnssRaw/V2XPosition`，运行时不会
导入 `gnss_comm`。本仓库的完整安装和 sample 声明了 `gnss_comm/ublox_driver`
运行依赖，可用 `fetch_gnss_dependencies.sh` 一次获取。需要恢复星历等原始 ROS
类型时，两端必须安装相同版本的 `gnss_comm`，确保 ROS type 和 MD5 一致。

### 星历与其他 GNSS 原始消息

`serialized_ros_adapter.py` 默认订阅：

```text
/ublox_driver/ephem
/ublox_driver/glo_ephem
/ublox_driver/iono_params
/ublox_driver/time_pulse_info
```

它将 ROS type、MD5 和序列化数据封装为 `V2XSerializedRos`。接收设备安装了对应
消息包时，会自动反序列化并发布到：

```text
/v2x/remote/ublox_driver/ephem
/v2x/remote/ublox_driver/glo_ephem
/v2x/remote/ublox_driver/iono_params
/v2x/remote/ublox_driver/time_pulse_info
```

未安装对应类型时，原始数据仍保留在 `/v2x/rx/serialized_ros`，不会丢失。
自定义消息列表：

```bash
rosrun v2x_obu_bridge serialized_ros_adapter.py \
  _input_topics:="[/ublox_driver/ephem,/my_gnss/custom]"
```

## 手动位置交互样例

发送模拟上海 LLA、5 m/s 东向速度和四元数：

```bash
rosrun v2x_obu_bridge example_cluster_publisher.py \
  _latitude_deg:=31.2304 \
  _longitude_deg:=121.4737 \
  _altitude_m:=4.0 \
  _speed_mps:=5.0 \
  _heading_deg:=0.0
```

接收：

```bash
rosrun v2x_obu_bridge example_cluster_subscriber.py
```

### 双设备验收

先在 A、B 两端启动 bridge。A 端发送模拟位置：

```bash
rosrun v2x_obu_bridge example_cluster_publisher.py \
  _latitude_deg:=31.2304 \
  _longitude_deg:=121.4737 \
  _altitude_m:=4.0 \
  _speed_mps:=5.0
```

B 端应收到 A 的身份和位置：

```bash
rostopic echo -n 1 /v2x/rx/position
rostopic echo -n 1 /v2x/latency
rostopic echo /v2x/identity_status
```

交换 A/B 角色再测试一次，确认双向链路。验收至少记录：

- `sender_id`、`device_uid` 和 `session_id`；
- LLA、ENU 速度和四元数；
- `send_time`、`receive_time` 和 `latency_ms`；
- `/v2x/rx/position` 与 `/v2x/rx/gnss_raw` 的频率；
- `tcpdump` 中的丢包、重复包或异常分片。

## 时间戳与演示计算

bridge 在发送前写入 `send_time`，接收后写入 `receive_time`，并发布：

```text
latency_ns = receive_time - send_time
latency_ms = latency_ns / 1e6
```

`example_cluster_subscriber.py` 会对位置与 GNSS 消息现场执行同一计算：

```text
demo_latency=(receive-send)=2.431 ms
```

一程时延要求两台上位机使用 PTP、chrony 或 GNSS PPS 同步系统时钟。未同步时，
该值包含两台设备的时钟偏差；发送时间和接收时间本身仍可用于离线校正。

### PTP 硬件同步：OBU Master → 上位机 Slave

仓库提供两个独立脚本：

| 脚本 | 运行位置 | 时间方向 |
|---|---|---|
| `time_sync/ptp_obu_master.sh` | OBU | GNSS 驯服的 `CLOCK_REALTIME` → OBU 网卡 PHC → PTP Master |
| `time_sync/ptp_host_slave.sh` | ROS 上位机 | PTP Slave → 上位机网卡 PHC → `CLOCK_REALTIME` |

这种模式要求 OBU 的系统时钟已经由 GNSS/PPS 驯服，并且 OBU 与上位机网卡都支持
PTP 硬件时间戳。先在两端检查：

```bash
ethtool -T eth0                 # OBU
ethtool -T enp0s31f6            # 上位机，替换为实际网卡
```

必须包含：

```text
hardware-transmit
hardware-receive
hardware-raw-clock
```

上位机查找仓库脚本：

```bash
BRIDGE_DIR=$(rospack find v2x_obu_bridge)
ls "$BRIDGE_DIR/time_sync/ptp_host_slave.sh"
ls "$BRIDGE_DIR/time_sync/ptp_obu_master.sh"
```

当前 OBU 管理地址为 `192.168.1.101`。从 ROS 上位机执行 `scp`，将 Master
脚本复制到 OBU，然后赋予执行权限：

```bash
scp "$BRIDGE_DIR/time_sync/ptp_obu_master.sh" \
  root@192.168.1.101:/root/ptp_obu_master.sh

ssh root@192.168.1.101 \
  'chmod +x /root/ptp_obu_master.sh'
```

先在 OBU 启动 Master：

```bash
ssh root@192.168.1.101 \
  '/root/ptp_obu_master.sh start eth0'
```

再在 ROS 上位机启动 Slave：

```bash
sudo "$BRIDGE_DIR/time_sync/ptp_host_slave.sh" start enp0s31f6
```

如果不传网卡名，脚本会交互选择：

```bash
sudo "$BRIDGE_DIR/time_sync/ptp_host_slave.sh"
```

检查上位机状态和实时日志：

```bash
sudo "$BRIDGE_DIR/time_sync/ptp_host_slave.sh" status
sudo "$BRIDGE_DIR/time_sync/ptp_host_slave.sh" logs
```

正常时 `ptp4l` 会进入 `SLAVE`，`phc2sys` 伺服状态会稳定到 `s2`。还可检查：

```bash
sudo pmc -u -b 0 'GET PORT_DATA_SET'
sudo pmc -u -b 0 'GET CURRENT_DATA_SET'
sudo pmc -u -b 0 'GET TIME_STATUS_NP'
sudo tcpdump -ni enp0s31f6 'udp port 319 or udp port 320'
```

PTP 运行日志位于：

```text
OBU:    /run/v2x-ptp-master/{ptp4l,phc2sys}.log
Host:   /run/v2x-ptp-slave/{ptp4l,phc2sys}.log
```

`/run` 重启后会清空。需要保存到 workspace 时：

```bash
mkdir -p "$HOME/v2x_ws/log/ptp"
sudo "$BRIDGE_DIR/time_sync/ptp_host_slave.sh" logs | \
  tee -a "$HOME/v2x_ws/log/ptp/ptp_slave_$(date +%Y%m%d_%H%M%S).log"
```

停止 Slave 会自动恢复启动前正在运行的 chrony/systemd-timesyncd/ntp 服务：

```bash
sudo "$BRIDGE_DIR/time_sync/ptp_host_slave.sh" stop
ssh root@192.168.1.101 '/root/ptp_obu_master.sh stop'
```

不要让 chrony、systemd-timesyncd 和 PTP Slave 同时调整上位机
`CLOCK_REALTIME`。Slave 脚本会在启动时停止这些服务，并在 `stop` 时恢复。
脚本强制使用硬件模式 `-H`；无 PHC 的网卡会直接报错，不会静默降级为软件时间戳。

每辆车的 OBU—上位机如果是独立直连链路，可以各自运行一套 Master/Slave。如果
多个 OBU Master 接入同一个二层网络和同一 PTP domain，BMCA 会在它们之间选出
一个 Grandmaster，不能再假设每台上位机跟随自己的 OBU；这种拓扑应使用隔离
VLAN/PTP domain，或统一使用一个 Grandmaster。

PTP 模式下 chrony 已停止，因此 `/v2x/time_sync_status` 会显示 chrony
不可用；此时把 `/v2x/latency` 录入 rosbag，并同时保存上述 PTP 日志。

### 配置 chrony

选择两台/多台车辆都能访问的同一个 NTP 服务器，例如 `192.168.10.1`。每台车
执行：

```bash
rosrun v2x_obu_bridge configure_time_sync.sh 192.168.10.1
```

脚本会安装 chrony，在现有配置中加入一个有明确标记的
`server 192.168.10.1 iburst prefer` 配置块，保存原始配置备份，重启服务并等待
系统偏差进入 10 ms。首次执行的 `makestep` 可能跳变系统时间，因此应在启动
rosbag、定位算法和其他时间敏感程序之前运行。

手工检查：

```bash
timedatectl status
chronyc tracking
chronyc sources -v
chronyc waitsync 12 0.01 0 5
rosparam get /use_sim_time
```

### 将同步状态记录到 ROS 和文件

`receiver_pvt_example.launch` 默认启动 `time_sync_monitor.py`，每秒读取
`chronyc -c tracking` 并发布：

```text
/v2x/time_sync_status
```

消息包含：

- 本机相对 chrony/NTP 时钟的 `system_time_offset_sec`；
- 最近偏差和 RMS 偏差；
- `root_delay_sec`、`root_dispersion_sec`；
- `|offset| + dispersion + root_delay/2` 误差上界；
- stratum、参考源、更新时间和同步状态。

只发布 ROS topic：

```bash
roslaunch v2x_obu_bridge time_sync_monitor.launch
rostopic echo /v2x/time_sync_status
```

同时保存到 workspace 指定目录：

```bash
roslaunch v2x_obu_bridge time_sync_monitor.launch \
  log_dir:=$HOME/v2x_ws/log/time_sync
```

文件格式为逐行 JSON：

```text
~/v2x_ws/log/time_sync/time_sync_<host>_<time>.jsonl
```

启动完整 PVT 链路时直接传递日志目录：

```bash
roslaunch v2x_obu_bridge receiver_pvt_example.launch \
  time_sync_log_dir:=$HOME/v2x_ws/log/time_sync
```

### 录制 V2X latency 与时间同步偏差

以下脚本每五分钟切分 rosbag，并同时录制 `/v2x/latency`、
`/v2x/time_sync_status`、F9P 和 V2X 收发话题：

```bash
rosrun v2x_obu_bridge record_v2x_bag.sh \
  $HOME/v2x_ws/log/bags
```

第二个参数可以修改切分周期：

```bash
rosrun v2x_obu_bridge record_v2x_bag.sh \
  $HOME/v2x_ws/log/bags 10m
```

回放/检查：

```bash
rosbag info $HOME/v2x_ws/log/bags/*.bag
rostopic echo /v2x/time_sync_status
rostopic echo /v2x/latency
```

`root_delay_sec` 是 chrony 到参考时钟的累计网络路径延迟，不是 OBU 消息时延。
分析 OBU 单程 latency 时，应将同一时刻的两车 `system_time_offset_sec` 一起保存，
用来判断 `receive_time - send_time` 是否受系统时钟偏差影响。

建议：

- 普通以太网测试使用同一个 NTP/chrony 服务器；
- 亚毫秒测量使用硬件时间戳 PTP；
- 无网络场景使用 GNSS PPS 驯服两端系统时钟；
- 实机运行时保持 `/use_sim_time=false`；
- 系统时间跳变期间不要把单次 `latency_ms` 当作真实网络时延。

检查：

```bash
rostopic echo /v2x/latency
rostopic hz /v2x/rx/position
rostopic hz /v2x/rx/gnss_raw
rostopic echo /v2x/identity_status
```

## 开机自启动

以下 systemd 示例以 Noetic、用户 `robot` 和
`/home/robot/v2x_ws` 为例。Melodic 设备只需把两处 `noetic` 改为 `melodic`。

创建 `/etc/systemd/system/v2x-obu-bridge.service`：

```ini
[Unit]
Description=ROS1 V2X OBU bridge
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=robot
SupplementaryGroups=dialout
Environment=ROS_HOME=/home/robot/.ros
ExecStart=/bin/bash -lc 'source /opt/ros/noetic/setup.bash && source /home/robot/v2x_ws/devel/setup.bash && exec roslaunch v2x_obu_bridge ublox_v2x_system.launch'
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
```

如果 `ublox_driver` 由另一个服务管理，把上面 `ExecStart` 中的
`ublox_v2x_system.launch` 改为 `receiver_pvt_example.launch`，避免重复启动
驱动。启用并查看日志：

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now v2x-obu-bridge.service
systemctl status v2x-obu-bridge.service
journalctl -u v2x-obu-bridge.service -f
```

不要在 root 与普通用户下混用多个 bridge 实例，否则会争用 UDP `7202`。

## 故障排查

| 现象 | 重点检查 |
|---|---|
| `Address already in use` | `ss -lunp | grep 7202`，停止重复 bridge 或修改 `local_rx_port` |
| 能发送但无接收 | OBU 的 `tx_ip_addr/tx_port`、UFW、网卡子网、`tcpdump` |
| `IDENTITY_CONFLICT` | 两台设备是否复制了同一 `device_uid` 或 machine-id |
| `/receiver_pvt` 不发布 | 串口权限、波特率、`online/to_ros`、NAV-PVT 是否启用、天线信号 |
| `/range_meas` 不发布 | 接收机是否启用 RXM-RAWX，驱动是否收到原始观测 |
| 适配器提示缺少 `gnss_comm` | 运行依赖脚本、重新 `catkin_make` 并 source 工作空间 |
| 星历不在 `/v2x/remote/*` 发布 | 接收端消息类型未安装，或两端 ROS MD5 不一致 |
| `latency_ms` 为负或很大 | 两端系统时钟未同步或发生时间跳变 |
| 分片频繁丢失 | 检查链路 MTU、丢包率；适当减小 `max_datagram_bytes` |
| Melodic 脚本语法错误 | 确认通过 `rosrun/roslaunch` 启动且使用 Python 2.7 catkin 环境 |
| Noetic 找不到 `python` | 不要直接执行源文件；重新 `catkin_make` 后使用 `rosrun/roslaunch` |
| C++ 节点找不到 `libcrypto` | 安装 `libssl-dev` 后重新 `catkin_make`，并确认工作空间已 source |

快速收集诊断信息：

```bash
echo "ROS_DISTRO=$ROS_DISTRO"
rosversion -d
rospack find v2x_obu_bridge
rosnode list
rostopic list | grep -E 'v2x|ublox'
rostopic hz /v2x/rx/position
ss -lunp
ip route
```

## 安全说明

V2XC v5 提供 CRC、身份冲突检查和重复包抑制，但不提供加密、身份认证或防重放
密钥。生产环境应：

- 将 OBU 和上位机放在隔离 VLAN/专用网口；
- 只开放需要的 UDP 端口，不把 `7201/7202` 暴露到公网；
- 使用系统防火墙限制来源网段；
- 对远程运维使用 VPN/SSH，不通过 bridge 传输控制凭据；
- 固定并归档 ROS、Ubuntu、依赖 revision 和最终部署镜像。

## 协议

V2XC v5 线协议头包含：

```text
magic/version/type/priority
sequence/message_id
send_time/session_id/TTL
sender_id/device_uid/target
fragment_index/count/total_length/CRC32
```

默认 UDP 数据报不超过 1200 bytes；较大的 ROS 序列化消息自动分片。v5 与早期
本地原型的 v4 不兼容，两端必须运行相同版本。

C++ 协议实现位于 `include/v2x_obu_bridge/wire_protocol.hpp` 和
`src/wire_protocol.cpp`，可作为 catkin 库 `v2x_wire_protocol` 被其他 C++ 节点
链接。`src/obu_udp_bridge_node.cpp` 实现 ROS pub/sub、UDP socket、身份冲突、
分片重组、去重、时间戳和延迟发布。

## 测试

Noetic / Python 3：

```bash
python3 -m unittest discover -s tests -v
```

Melodic / Python 2.7：

```bash
python2 -m unittest discover -s tests -v
```

本地 C++/catkin 测试：

```bash
catkin_make
catkin_make run_tests_v2x_obu_bridge
catkin_test_results --verbose build/test_results/v2x_obu_bridge
```

C++ gtest 使用 Python `struct.pack("!4sBBBBIIQQIHHIIHHHH", ...)` 生成的固定
参考向量，验证完整字节序、CRC32、分片和损坏检测。Python 测试覆盖 UDP 分片、
乱序重组、CRC、重复消息窗口、身份冲突和自环抑制。
GitHub Actions 使用 ROS 官方最终镜像分别执行：

- Noetic/Focal：完整 `gnss_comm + ublox_driver + bridge` 的 `catkin_make`，
  C++ gtest、Python 3 协议与语法测试；
- Melodic/Bionic：完整 `gnss_comm + ublox_driver + bridge` 的 `catkin_make`，
  C++ gtest、Python 2.7 协议与语法测试。

每次发版前建议再在实际 OBU、GNSS 串口和目标 CPU 架构上完成“双设备验收”。

## 参考

- [hku-mars/Swarm-LIO2 UDP bridge](https://github.com/hku-mars/Swarm-LIO2/tree/main/udp_bridge)
- [HKUST-Aerial-Robotics/gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm)
- [HKUST-Aerial-Robotics/ublox_driver](https://github.com/HKUST-Aerial-Robotics/ublox_driver)

## License

MIT
