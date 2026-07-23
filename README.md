# v2x_obu_bridge

面向 ROS1 的双向 UDP V2X bridge。它将车辆位置状态和 GNSS 原始观测通过
OBU/RSU 透明传输链路发送到其他设备，并在接收端恢复成 ROS 消息。

支持 ROS Melodic/Noetic、Python 2.7/3，无第三方 Python 依赖。默认配置适配
CB-LS20 类 OBU 的 UDP `7201/7202` 透明传输方式。

## 功能

- 双向发送/接收 LLA、ENU 速度和姿态四元数。
- 双向发送/接收 GNSS 原始观测：GNSS week/TOW、卫星号、频率、CN0、伪距、
  载波相位、多普勒和跟踪状态。
- 透明转发 GNSS 星历、GLONASS 星历、电离层参数、PPS 时间等可选 ROS 类型。
- 支持 UDP 分片、乱序重组、CRC32、TTL 和最大报文限制。
- 每条消息携带发送时间，接收端补充接收时间并发布延迟结果。
- 稳定设备 UID、启动 session 和消息去重窗口避免 ID 与重复报文问题。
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
| 身份状态 | `/v2x/identity_status` | `std_msgs/String` |

`V2XPosition` 复用标准 ROS 类型：

- LLA：`sensor_msgs/NavSatFix`
- 速度：`geometry_msgs/Vector3`
- 姿态：`geometry_msgs/Quaternion`，顺序为 `x, y, z, w`
- PVT 质量：GNSS week/TOW、fix、差分/RTK 状态、卫星数、MSL 高度、PDOP 和速度精度

默认示例使用 ENU：`x=east, y=north, z=up`。

## 快速启动

```bash
cd ~/catkin_ws/src
git clone <本仓库 URL>
./v2x_obu_bridge/scripts/fetch_gnss_dependencies.sh  # 使用 u-blox 时
cd ..
catkin_make
source devel/setup.bash
roslaunch v2x_obu_bridge obu_bridge.launch
```

无需编辑 YAML。默认值：

```text
OBU:        192.168.0.101:7201
本机监听:   0.0.0.0:7202
device_id: <主机名>-<device_uid 前 8 位>
device_uid: SHA256(machine-id + MAC) 的前 128 位
```

`fetch_gnss_dependencies.sh` 会把经过本项目验证的 `gnss_comm` 和
`ublox_driver` 固定版本克隆到同一 `src/` 目录。已有仓库不会被覆盖。使用
`vcstool` 时也可执行：

```bash
vcs import . < v2x_obu_bridge/dependencies.repos
```

如需覆盖参数，复制 `config/default.yaml`，或直接设置私有参数。

## OBU 配置

OBU 透明传输参考值：

```text
pc5_data_proxy_enable=1
wms_dsmp_enable=0
sps_service_id=111
tx_ip_addr=<运行 bridge 的上位机 IP>
tx_port=7202
```

OBU 接收上位机数据的端口为 `7201`。两端设备都启动本 bridge 后，发送与接收
话题即可双向交互。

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

## u-blox PVT 位置样例

依赖：

- [HKUST-Aerial-Robotics/gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm)
- [HKUST-Aerial-Robotics/ublox_driver](https://github.com/HKUST-Aerial-Robotics/ublox_driver)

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
roslaunch ublox_driver ublox_driver.launch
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

消息结构参考 `gnss_comm/GnssTimeMsg`、`GnssObsMsg` 和 `GnssMeasMsg`，但 bridge
本身不强制依赖 `gnss_comm`。只有启动 u-blox 适配器时才需要该包。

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

检查：

```bash
rostopic echo /v2x/latency
rostopic hz /v2x/rx/position
rostopic hz /v2x/rx/gnss_raw
rostopic echo /v2x/identity_status
```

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

## 测试

纯 Python 协议测试无需 ROS：

```bash
python3 -m unittest discover -s tests -v
```

测试覆盖 UDP 分片、乱序重组、CRC、重复消息窗口、身份冲突和自环抑制。
GitHub Actions 还会在 ROS Noetic 容器中执行真实 `catkin_make`。

## 参考

- [hku-mars/Swarm-LIO2 UDP bridge](https://github.com/hku-mars/Swarm-LIO2/tree/main/udp_bridge)
- [HKUST-Aerial-Robotics/gnss_comm](https://github.com/HKUST-Aerial-Robotics/gnss_comm)
- [HKUST-Aerial-Robotics/ublox_driver](https://github.com/HKUST-Aerial-Robotics/ublox_driver)

## License

MIT
