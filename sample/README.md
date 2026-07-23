# 手动 Receiver PVT → V2X OBU 完整样例

这个样例在没有连接 u-blox 接收机时，发布与
`HKUST-Aerial-Robotics/ublox_driver` 完全相同的 PVT ROS 消息：

```text
gnss_comm/GnssPVTSolnMsg
```

完整发送链路：

```text
sample/config/manual_receiver_pvt.yaml
  → /ublox_driver/receiver_pvt
  → receiver_pvt_adapter.py
  → /v2x/tx/position
  → obu_udp_bridge_cpp
  → 本地 OBU:7201
  → PC5
  → 对端 OBU
  → 对端 bridge:7202
  → /v2x/rx/position
```

这不是一个近似的自定义 PVT 消息。样例直接导入
`gnss_comm.msg.GnssPVTSolnMsg`；它也是 `ublox_driver` 解析
`UBX-NAV-PVT` 后发布到 `/ublox_driver/receiver_pvt` 的类型。因此从手动数据切换到
真实接收机时，PVT 适配和 OBU bridge 无需改变。

## 1. 安装依赖

将三个仓库放在同一个 catkin workspace 的 `src/` 下：

```bash
mkdir -p ~/v2x_ws/src
cd ~/v2x_ws/src
git clone https://github.com/Arthurqi0825/v2x_obu_bridge.git
./v2x_obu_bridge/scripts/fetch_gnss_dependencies.sh

cd ~/v2x_ws
source /opt/ros/$ROS_DISTRO/setup.bash
catkin_make
source devel/setup.bash
```

脚本会拉取项目固定并验证过的 `gnss_comm` 和 `ublox_driver` 版本。ROS Melodic 和
Noetic 使用相同命令。

确认真实消息可用：

```bash
rosmsg show gnss_comm/GnssPVTSolnMsg
rospack find ublox_driver
```

## 2. 配置 OBU

默认 bridge 参数：

```text
OBU IP:        192.168.0.101
OBU RX port:   7201
主机 RX port:  7202
```

OBU 透明传输参考配置：

```text
pc5_data_proxy_enable=1
wms_dsmp_enable=0
sps_service_id=111
tx_ip_addr=<本端 ROS 主机 IP>
tx_port=7202
```

发送端和接收端 OBU 的 `sps_service_id` 必须一致。

## 3. 编辑手动 PVT

修改：

```text
sample/config/manual_receiver_pvt.yaml
```

其中字段名称、单位和 NED 速度约定均来自
`gnss_comm/GnssPVTSolnMsg`。例如：

```yaml
message:
  time:
    week: 2420
    tow: 345600.0
  fix_type: 3
  valid_fix: true
  diff_soln: true
  carr_soln: 2
  num_sv: 18
  latitude: 31.2304
  longitude: 121.4737
  altitude: 10.0
  height_msl: 4.0
  h_acc: 0.02
  v_acc: 0.04
  p_dop: 0.9
  vel_n: 0.0
  vel_e: 5.0
  vel_d: 0.0
  vel_acc: 0.05
```

`advance_tow_with_ros_time: true` 会在运行期间自动推进 TOW，并在跨周时增加 week。
设置为 `false` 可反复发送固定 GNSS 时刻。

## 4. 启动发送端

连接发送端 OBU 后执行：

```bash
roslaunch v2x_obu_bridge receiver_pvt_obu_sample.launch
```

这个命令默认同时启动：

- 手动 `GnssPVTSolnMsg` 发布器；
- `receiver_pvt_adapter.py`；
- C++ OBU bridge。

验证三级话题：

```bash
rostopic echo -n 1 /ublox_driver/receiver_pvt
rostopic echo -n 1 /v2x/tx/position
rostopic hz /v2x/tx/position
```

运行期间可以直接修改 ROS 参数，不必重启：

```bash
rosparam set /manual_receiver_pvt/message/latitude 31.2305
rosparam set /manual_receiver_pvt/message/longitude 121.4738
rosparam set /manual_receiver_pvt/message/vel_n 3.0
rosparam set /manual_receiver_pvt/message/vel_e 4.0
rosparam set /manual_receiver_pvt/message/carr_soln 1
```

发布器每个周期重新读取参数，下一帧立即生效。直接编辑 YAML 文件后则需要重启
launch。

若 OBU 参数不是默认值，复制并修改 bridge 配置：

```bash
cp config/default.yaml config/vehicle_a.yaml

roslaunch v2x_obu_bridge receiver_pvt_obu_sample.launch \
  bridge_config:=$(rospack find v2x_obu_bridge)/config/vehicle_a.yaml
```

## 5. 接收端验证

对端连接另一台 OBU，启动普通 bridge：

```bash
roslaunch v2x_obu_bridge obu_bridge.launch
```

查看收到并整理后的数据：

```bash
rostopic echo /v2x/rx/position
rostopic echo /v2x/latency
rostopic hz /v2x/rx/position
```

`/v2x/rx/position` 应包含：

- 发送设备的 `sender_id/device_uid/session_id/sequence`；
- `send_time/receive_time`；
- `sensor_msgs/NavSatFix lla`；
- 从 u-blox NED 转换后的 ROS ENU 速度；
- 根据水平速度计算的 course-over-ground 四元数；
- fix、RTK、卫星数和精度信息。

发送端执行：

```bash
sudo tcpdump -ni eth0 'udp port 7201 or udp port 7202'
```

应看到主机向本地 OBU `192.168.0.101:7201` 发送。接收端应看到本地 OBU 向主机
`7202` 发送。完成 A→B 后交换角色，验证双向链路。

## 6. 切换到真实 u-blox

编辑 `ublox_driver/config/driver_config.yaml` 中的串口和波特率，然后运行同一个
launch：

```bash
roslaunch v2x_obu_bridge receiver_pvt_obu_sample.launch \
  manual_pvt:=false \
  ublox_config:=$(rospack find ublox_driver)/config/driver_config.yaml
```

此时数据源变为：

```text
真实 u-blox → ublox_driver → gnss_comm/GnssPVTSolnMsg
```

下游的 `receiver_pvt_adapter.py`、`V2XPosition` 和 OBU bridge 保持不变。

## 7. 只验证转换，不发送到 OBU

```bash
roslaunch v2x_obu_bridge receiver_pvt_obu_sample.launch \
  start_bridge:=false
```

然后检查：

```bash
rostopic echo /ublox_driver/receiver_pvt
rostopic echo /v2x/tx/position
```

## 8. 常见问题

| 现象 | 检查 |
|---|---|
| 找不到 `gnss_comm/GnssPVTSolnMsg` | 依赖是否位于同一 workspace，是否重新 `catkin_make` 和 source |
| `/receiver_pvt` 有数据但 `/v2x/tx/position` 没有 | 查看 `receiver_pvt_to_v2x` 日志和话题类型 |
| `/v2x/tx/position` 有数据但对端收不到 | OBU `7201→7202` 透明传输、PC5 Service ID、防火墙和 tcpdump |
| 经度纬度不更新 | YAML 修改后重启，或使用 `rosparam set` 在线修改 |
| 姿态不是车体姿态 | NAV-PVT 没有 IMU 姿态；四元数仅表示水平地速航向 |
| latency 为负数 | 两端系统时钟未同步；使用同一 chrony/PTP/PPS 时间源 |
