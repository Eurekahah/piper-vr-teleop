# PiperX VR Teleop

使用 Quest 3S 右手柄遥操桌面 AgileX PiperX 机械臂。通过 WebXR 透视模式、USB ADB reverse/WebSocket、无线 WebRTC DataChannel 与官方 pyAgxArm SDK (SocketCAN) 实现单手六自由度控制。

其他机器人项目移植无线遥操时，参见 [Quest 无线机器人遥操迁移指南](docs/wireless_vr_teleop_handoff_zh.md)，包含实测问题、网络配置、传输协议、控制器设计及验收方法。

## 安装

Linux（已在 Ubuntu / Python 3.12 上验证），需要 USB CAN 适配器、ADB 和具备 USB 调试授权的 Quest 3S。

```bash
git clone https://github.com/Eurekahah/piper-vr-teleop.git
cd piper-vr-teleop
uv venv --python 3.12
source .venv/bin/activate
uv pip install -e '.[test]'
```

也可使用 Python venv 和 pip 安装。依赖固定官方 [pyAgxArm](https://github.com/agilexrobotics/pyAgxArm) 提交，驱动使用 PiperX v189 profile（已读取实机 S-V1.9-1 固件）。

## 硬件连接

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -details link show can0
adb devices
adb reverse tcp:8765 tcp:8765
python -m piper_teleop --check
```

如果 CAN 已启用但波特率不正确，先停止正在运行的控制程序，再将接口 down 后按正确波特率启动。

## 运行

```bash
# 模拟机械臂，测试 WebXR 和控制逻辑
python -m piper_teleop

# 实机遥操
python -m piper_teleop --real
```

在 Quest Browser 打开 `http://localhost:8765`，点击 Enter Passthrough。USB HTTP 服务监听主机 loopback，USB 转发不依赖外部网络。

无线访问同时启用。将 Quest 与主机连接到同一局域网，打开终端打印的`https://<主机IP>:8765` 地址。首次访问自签名证书时，在 Quest Browser 确认继续访问。无线使用 HTTPS 信令和 WebRTC DataChannel（UDP），满足 WebXR 安全上下文要求。USB 默认采用 HTTP/WebSocket。页面可手动切换传输方式。局域网内设备可直接连接，请在可信网络中使用。USB 和无线共用一个控制会话，切换连接前关闭原页面。可用 `--lan-ip` 指定网卡 IP，`--https-port` 修改 HTTPS 端口，`--usb-only` 禁用无线。无线 TLS 需要系统安装 openssl。

1. 松开侧握键，水平将右手柄指向机械臂基座 +X 方向。
2. 按下摇杆完成朝向标定。
3. 按住 Grip 建立相对位姿参考，移动/旋转手柄控制法兰。
4. 松开 Grip 暂停跟随，再次握紧可重新接管。

| 输入 | 操作 |
|---|---|
| Grip | 按住跟随，松开暂停 |
| 摇杆按下（Grip 松开） | 朝向标定 |
| 摇杆上下（Grip 松开） | 调整平移灵敏度 |
| Trigger | 松开张开，按下闭合；按压程度控制闭合速度与力度 |
| Grip + 摇杆按下 | 夹持力达到阈值时锁定夹持，再按解除 |
| Grip 三次短按、松开 | 关节空间低速返回收起姿态 |
| 收起时再次按 Grip | 取消收起 |
| A+B | 锁定软件停止，重启恢复 |

100 mm 夹爪开合行程来自本机固件反馈，力控制适配 SDK 1–3 N。收起姿态参考隔壁 AS2W PiperX 配置，关节角为 [0, 28.65, -28.65, 0, 0, 0] 度。本机已验证到达此姿态。

## 参数

```bash
python -m piper_teleop --help
python -m piper_teleop --real --channel can0 --port 8765 \
  --lower -0.05 -0.15 0.22 --upper 0.35 0.15 0.45 \
  --gripper-width 0.1 --home-deg 0 28.65 -28.65 0 0 0
```

位置单位为米，收起关节角单位为度。默认工作空间为法兰位置范围，需按桌面、夹爪和工装尺寸调整。首次运动应保持低速并准备物理急停。跟随和收起均使用关节伺服控制。当前未实现完整机械臂、桌面及障碍物碰撞检测；软件停止和反馈超时停止发送更新，不能代替硬件急停。

## 关节伺服

实机模式在独立线程按单调时钟每 5 ms 调度一次。按住 Grip 后，控制器从实测关节角接管，使用官方 SDK 正运动学计算数值雅可比，通过阻尼最小二乘法逐周期求解关节增量，调用 `move_js`。三击收起直接使用关节目标，经过同一限速器。松开 Grip 结束跟随，下一次接管重新读取关节位置。

- 单关节目标速度上限 0.25 rad/s，加速度斜坡 2 rad/s²。关节目标与反馈偏差超过 0.05 rad 时中断跟随。关节或法兰反馈超过 50 ms、VR 输入超过 150 ms 时暂停。
- 终端的 `JS Hz` 为统计窗口内每秒成功返回的 SDK 调用次数，`missed` 为跳过的调度周期数。持续跟随时目标为 200 Hz，空闲时为零。Python 和普通 Linux 的调度存在抖动。
- `move_js` 由主机负责平滑。首次实机验证请在空旷位置空载小幅往返，观察换向、松握、收起和反馈超时。局部逆解在奇异位姿附近会降低跟随精度。笛卡尔误差通过饱和限制，平移残差上限 20 mm，旋转残差上限 0.12 rad。实测关节与下发关节角偏差超过 0.05 rad 仍然停止。

## 项目结构

- `piper_teleop/__main__.py` — WebSocket / WebRTC 信令服务、控制循环和命令行入口
- `piper_teleop/rtc.py`、`transport.py`、`network.py` — UDP 数据通道、时间戳验证、LAN HTTPS
- `piper_teleop/index.html` — Quest WebXR 实时输入
- `piper_teleop/control.py` — 标定、离合、位姿映射及速度限制
- `piper_teleop/servo.py` — 局部逆解、关节速度和加速度限制
- `piper_teleop/robot.py` — 实机 SDK、反馈及模拟接口
- `piper_teleop/gripper.py` — Trigger 速度和力控制
- `piper_teleop/home.py` — 三击识别和收起控制
- `tests/` — 不连接硬件的单元测试

```bash
python -m pytest -q
```

## 后续工作

当前分支提供实机遥操。D405 RGB-D 数采及 LeRobot 数据导出尚待实现，Orin NX ARM64 实机部署尚待验证。核心遥操不依赖 ROS、Isaac Lab 或 GPU，Orin NX 可沿用 SocketCAN、ADB 和独立 Python 环境。

## 无线延迟排查

- 优先使用同一 5 GHz 局域网，机器人主机有条件时通过网线接入路由器。
- Linux 无线网卡的省电模式可能造成几十到上百毫秒的延迟尖峰。可通过 `iw dev wlp4s0 get power_save` 检查，使用 `sudo iw dev wlp4s0 set power_save off` 临时关闭。网卡名称按实际设备调整。
- 服务端每 20 ms 独立发送主机单调时钟时间戳，浏览器按 WebXR 帧实时发送手柄数据并回传最近时间戳。发送缓冲有积压时跳过当前帧，时间戳年龄超过 150 ms 的采样被拒绝。旧缓存页面仍支持接收时间超时判断，终端会提示刷新页面以启用时间戳检查。终端的 `VR age bound ms` 是采样年龄的保守上界，包含往返传输及浏览器采样等待。
- 无线链路现已采用 WebRTC DataChannel（无序、零重传）传输实时手柄姿态。机器人本地独立运行控制循环和输入超时保护。跨网段使用时可能需要 TURN 或 VPN，当前只配置局域网 ICE 主机候选。

### 2026-12-21 排查记录（Ubuntu 主机 + Quest 3S）

关闭主机网卡省电模式前，向网关发送 20 次 Ping，平均 35.42 ms、最大 84.47 ms、丢包 20%。关闭后 20 次 Ping 平均 1.32 ms、最大 5.87 ms、无丢包；后续 100 次 Ping 平均 1.34 ms、最大 10.21 ms、无丢包。

本机 NetworkManager 已将 `209_Wifi_5G` 配置的省电模式持久化为 disable。其他主机按实际无线网卡和配置名称执行：

```bash
nmcli -t -f NAME,DEVICE connection show --active
sudo iw dev wlp4s0 set power_save off
sudo nmcli connection modify 209_Wifi_5G 802-11-wireless.powersave 2
iw dev wlp4s0 get power_save
```

Quest 到主机通过 ADB shell Ping 测得平均 17.33 ms（5 次、无丢包）。此外，使用真实 Quest 的 ADB netcat 验证 USB HTTP 返回 200，及通过无线 TCP 连接成功完成 TLS 握手。本机模拟客户端验证两个入口均能接收有效位姿、拒绝过期时间戳并恢复。实际 WebXR 体验仍需佩戴头显测试。

早期逐帧确认方案把采样频率限制在网络往返时间内，还可能拒绝没有时间戳的旧页面。现已改为独立周期探测，禁用 HTML 缓存，进入透视会话时才建立 WebSocket，退出时释放连接。终端将打印连接来源、首次有效位姿及具体追踪丢失原因。

| 日志 | 排查方法 |
|---|---|
| Waiting for valid VR pose / VR age bound ms None | 尚无有效帧。确认 Quest 已进入 Passthrough，检查是否出现连接及首次有效位姿日志 |
| VR connection refused | 另一个遥操会话仍连接，退出该会话再连接 |
| Legacy VR page | 刷新浏览器，加载支持时间戳的新页面 |
| VR sample age bound exceeded | 网络或浏览器调度造成时间戳过旧 |
| VR tracking event | Quest 原生追踪状态异常，查看具体原因 |
| IK / Joint tracking error | 机械臂伺服跟踪异常，与 WebXR 数据缺失分别排查 |

USB 用 `http://localhost:8765`（ADB reverse），Wi-Fi 用 `https://192.168.31.148:8765`（同一局域网，接受自签名证书）。UFW 已允许当前网段访问 TCP 8765 和备用 TCP 8766。

### 2026-12-21 后续修复（持续 200–320 ms 时间戳过期）

实机日志持续出现 VR sample age bound exceeded 200–320 ms。主机 TCP 连接统计显示实际 RTT 约 13–15 ms，但 TCP 重传超时约 213 ms，且有重传。WebSocket 基于有序 TCP，丢失报文重传时后续位姿会等待。因此 Wi-Fi 默认采用 WebRTC DataChannel（ordered=false，maxRetransmits=0），每条手柄消息带序号，接收端丢弃乱序旧消息，继续使用 150 ms 的采样年龄检查和输入超时保护。UDP 连接通过 HTTPS /offer 交换 SDP，实际数据经过 ICE/DTLS/SCTP 传输。

更新环境：

```bash
uv pip install -e '.[test]'
python -m piper_teleop --real
```

主机 Linux 临时端口范围可通过 cat /proc/sys/net/ipv4/ip_local_port_range 查询。本机范围为 32768–60999，已添加仅针对 Quest 当前 IP（192.168.31.235）的 UFW 规则：

```bash
sudo ufw allow from 192.168.31.235 to any port 32768:60999 proto udp
```

Quest DHCP 地址发生变化时需要调整规则。监听页面仍为 TCP 8765，无线选 Auto 即使用 WebRTC，有线选 Auto 即使用 WebSocket。终端打印 WebRTC UDP data channel ready 和 First valid VR pose received 表示已建立数据连接并收到位姿。若需要对照 TCP，页面传输下拉栏可选择 WebSocket。

有线 IK 偶发中断也已修复。小幅笛卡尔跟踪误差采用残差限幅、阻尼逆解和关节速度及加速度限制，避免因误差超过原先 25 mm / 0.20 rad 硬阈值而退出跟随。真实关节跟踪偏差保护保持有效。

本机 aiortc 模拟客户端已通过真实 UDP 握手并连续发送 120 个手柄采样，操作者随后在真实 Quest/PiperX 上验证无线遥操明显改善。长时延迟量化及其他机器人平台尚待验证。
