# Quest 无线机器人遥操迁移指南

2026-12-21 · 来源为桌面 PiperX 与 Quest 3S 实机联调。

本文用于其他机器人项目复用 VR 输入及无线通信层，包括移动机器人、移动操作机器人和固定机械臂。PiperX 一侧采用官方 pyAgxArm SDK，其他平台应保留自己的运动学、控制器和执行器接口。

## 1. 已经观察到的故障和解决方案

| 现象 | 实测证据或原因 | 解决方式 |
|---|---|---|
| Wi-Fi 明显卡顿，有线较连贯 | 主机无线网卡开启省电；网关 Ping 出现丢包和约 84 ms 延迟尖峰 | 主机关闭 Wi-Fi power save，优先用网线接入路由器 |
| 频繁报 VR sample age bound exceeded 200–320 ms | TCP RTT 约 13–15 ms，但 RTO 约 213 ms，存在重传；符合 TCP 队头阻塞特征 | 无线姿态使用 WebRTC DataChannel 的无序、零重传模式 |
| 逐帧等待服务器 ACK 后，控制更新速度下降 | 帧率受往返时间限制，浏览器旧缓存页面也可能缺少时间戳 | 独立发送周期时间戳，手柄按 WebXR 帧推送，服务端保留最新有效样本 |
| HTTPS 能打开，但 VR 数据没有收到 | 自签证书、WSS 协议、ICE UDP 防火墙、其他标签页占用会话均需排查 | HTTPS 信令与 UDP 数据通道分别验证；在进入/退出 XR 会话时建立/释放连接 |
| 偶尔丢失追踪后每次都要重新标定 | 原先收到一次无效姿态或超时就清除整个朝向参考 | 短暂中断暂停运动，释放 Grip 后重新接管；长时间追踪丢失、参考空间 reset 或重新连接时重新标定 |
| 高频发送 move_p 时机械臂抖动 | 反复打断 PiperX 固件内部轨迹规划；行星减速箱还有机械背隙 | 主机局部 IK、限速限加速度，200 Hz move_js；其他机器人采用自身适合的伺服接口 |
| 有线偶发 IK tracking error，运动中断 | 原先用固定笛卡尔残差阈值作为退出条件 | 对残差限幅，使用阻尼逆解并保持关节跟踪保护 |

这里的 TCP 延迟机理与观测高度吻合，但没有在 Quest 端逐包抓包验证每一次超时。切换 WebRTC 后，操作者已在真实 Quest/PiperX 上确认无线遥操明显变好。

## 2. 推荐复用的体系结构

```text
Quest Browser
  WebXR controller pose + buttons
       │
       ├── USB: ADB reverse + localhost HTTP/WebSocket
       └── Wi-Fi: HTTPS SDP signaling + WebRTC DataChannel (UDP)
                           │
                 freshness + sequence validation
                           │
                   latest valid input frame
                           │
                 independent robot control loop
                           │
          robot-specific IK / gait / velocity controller
                           │
                   actuator SDK / ROS 2 / CAN
```

- 浏览器采样频率由 WebXR 会话决定，机器人控制周期独立于浏览器、网络和相机帧率。PiperX 采用 200 Hz；其他机器人按 SDK 和控制器能力选取对应频率。
- 使用最新值模型消费手柄输入。避免在 Python、ROS、浏览器等各层堆积待执行的姿态或速度命令。
- 无线控制姿态、按钮的连续状态可走同一个 DataChannel。当前配置为 `ordered: false, maxRetransmits: 0`，并以递增序号拒绝乱序旧帧。
- 重要离散事件（急停、任务开始/结束、数采保存确认等）后续项目应使用独立的可靠通道或本地锁存并确认，避免只依赖一次不可靠数据报。现有 PiperX 的 A+B 按住状态仍在连续输入帧上传输，不能替代真实急停。
- 视频回传可以独立使用 WebRTC 媒体轨或单独的数据链路。编码、解码、相机采集及数据写盘都应独立于控制循环。测试加入视频后控制信号的 P95/P99 抖动和丢失情况。
- 默认 LAN 模式没有公网 STUN/TURN。跨网段、NAT 或远程遥操需要额外接入 VPN 或 TURN，并重新测量延迟与失联行为。

## 3. 可直接参考的本仓库文件

| 文件 | 复用内容 |
|---|---|
| [piper_teleop/index.html](../piper_teleop/index.html) | WebXR 透视会话，USB/Wi-Fi 切换，WebRTC 建连，右手柄采样 |
| [piper_teleop/rtc.py](../piper_teleop/rtc.py) | aiortc DataChannel 接收适配器、发送积压判断和关闭 |
| [piper_teleop/transport.py](../piper_teleop/transport.py) | 主机单调时钟探测、输入时间戳验证 |
| [piper_teleop/network.py](../piper_teleop/network.py) | LAN IP 探测、HTTPS 自签证书生成 |
| [piper_teleop/__main__.py](../piper_teleop/__main__.py) | HTTPS /offer 信令、WebSocket、共享帧验证、独立控制线程及反馈监控 |
| [piper_teleop/control.py](../piper_teleop/control.py) | 手柄朝向标定、相对位姿离合及恢复 |
| [piper_teleop/servo.py](../piper_teleop/servo.py) | PiperX 局部逆解、误差饱和、关节轨迹平滑 |

移植 XLeVR 时，建议在现有 VR input provider 内复用 DataChannel 和时间戳验证，让上层仍消费原有的 controller pose / button / timestamp 表示。无需移植桌面机械臂的运动学、夹爪、收起角度和工作空间限制。

当前协议的关键字段：

- position 为 WebXR 米制位置，rotation 为 xyzw 顺序四元数，forward 为射线方向。
- grip、trigger、a、b、stick、axis 为按键和模拟量状态。
- seq 为连续递增的采样序号，xrReference 在 XR reference space reset 后递增。
- credit 为客户端最近收到的服务器单调时钟时间戳（秒）。

服务器每 20 ms 独立发出时间戳。客户端将最近收到的时间戳附在后续采样中，服务器以当前单调时钟减去该时间戳得到采样年龄的保守上界。它包含下行探测、浏览器采样等待及上行传输，因此不能当作单向延迟。避免使用未经同步的手机/头显和机器人系统时间直接相减。当前 150 ms 输入阈值是 PiperX 联调值，其他机器人应按速度、停机距离和测得的链路表现确定。

旧版浏览器页面缺少 credit 时仍可连接，服务器只用接收时间作超时判断并打印 Legacy VR page。在生产部署中建议统一客户端版本并要求 freshness 校验，避免积压旧命令被误判为新数据。

## 4. Linux 网络与部署配置

主机优先通过网线接入同一台 AP，Quest 连接 5 GHz 或 6 GHz Wi-Fi。避免漫游、访客网络隔离、跨多个无线中继等情况。主机若只能用 Wi-Fi，应关闭无线省电模式。以下为本机示例，网卡名和连接配置名按实际环境替换。

```bash
ip -br addr
nmcli -t -f NAME,DEVICE connection show --active
iw dev wlp4s0 link
iw dev wlp4s0 get power_save
sudo iw dev wlp4s0 set power_save off
sudo nmcli connection modify 209_Wifi_5G 802-11-wireless.powersave 2
iw dev wlp4s0 get power_save
```

当前同一 TCP 端口绑定两个独立地址。USB 使用 127.0.0.1:8765 的 HTTP；Wi-Fi 使用 LAN IP:8765 的 HTTPS。Quest Browser 的 WebXR 需要安全上下文，localhost 为例外。LAN IP 路径使用 TLS，初次访问本项目自签证书时需在头显确认继续访问。证书包含对应 IP 的 SAN，存储在 ~/.config/piper-teleop/tls，IP 改变时生成对应证书。其他项目可改用受信任的证书。

```bash
adb devices
adb reverse tcp:8765 tcp:8765
adb reverse --list
sudo ufw status numbered
cat /proc/sys/net/ipv4/ip_local_port_range
```

WebRTC 信令 TCP 放行并不代表 UDP ICE 已放行。aiortc 在本实现中使用系统临时 UDP 端口，当前主机范围为 32768–60999。以下命令仅为本实验室网段及当前 Quest 地址的配置示例：

```bash
sudo ufw allow from 192.168.31.0/24 to any port 8765 proto tcp
sudo ufw allow from 192.168.31.235 to any port 32768:60999 proto udp
```

Quest DHCP 地址变化后应更新 UDP 规则，可为头显设置 DHCP 地址保留。避免将此未认证遥操服务开放至公网。当前实现只允许一个控制会话；切换无线与有线时退出旧透视会话。不同机器人同网部署时需要使用各自 IP、端口和身份/会话管理。

Python 依赖为 aiohttp、aiortc、NumPy、SciPy，本仓库使用 Python 3.12 测试，实际安装的 aiortc 为 1.17.2。Orin NX/ARM64 应先验证 aiortc 及其 av、cryptography 等依赖的轮子和系统库是否可用，再接入机器人驱动。当前尚未在 Orin NX 实测。

## 5. 运动控制与失联

- 手柄朝向标定与 Grip 相对位姿接管独立。释放 Grip 时冻结跟随，下一次按下从真实机器人反馈重新建立参考；避免位姿跳变。
- 追踪短暂丢失时停止下发更新，保留朝向标定，恢复后要求释放 Grip 再接管。长期丢失、新会话或参考空间重置需重新标定。移动机器人失联时通常需要明确发送零速度或进入控制器已知的安全状态，必须结合底层看门狗验证。
- 本地机器人状态反馈超时和网络输入超时应分别检测。不可将最后一次收到的动作无限期缓存。
- 奇异点附近局部 IK 使用阻尼、残差饱和、关节限位及速度/加速度限制。PiperX 实例参数为关节速度 0.25 rad/s、加速度 2 rad/s²、关节目标与实测偏差上限 0.05 rad；其他机器人的参数要重新确定。
- 软件停止发送更新后底层可能继续执行最后目标，必须按具体控制器验证制动、保持、失能语义和硬件急停。PiperX 当前软件没有完整机械臂、桌面及障碍物避碰检测。

## 6. 本机测试数据与其他项目验收

| 测试 | 结果 |
|---|---|
| 主机到网关，开启省电，20 次 | 平均 35.42 ms，最大 84.47 ms，丢包 20% |
| 主机到网关，关闭省电，20 次 | 平均 1.32 ms，最大 5.87 ms，丢包 0% |
| 主机到网关，关闭省电，100 次 | 平均 1.34 ms，最大 10.21 ms，丢包 0% |
| Quest 到主机，5 次 Ping | 平均 17.33 ms，丢包 0% |
| USB HTTP、无线 TLS | 实际 Quest 通过 ADB 验证成功 |
| 模拟 WebRTC 客户端，120 帧，约 72 Hz | 平均年龄上界 11.42 ms，最大 22.42 ms；本机 UDP 握手和断开后 USB 重连成功 |
| 实际 Quest/PiperX 无线 WebRTC | 操作者确认遥操明显变好，尚无长时量化实机延迟结果 |

模拟客户端测试在本机运行，其结果不能直接套用于真实无线链路。其他项目应分别测试：

1. USB、无线、无相机负载下的连续输入及机器人本地循环频率。使用 `ss -tin` 查看 TCP RTT、RTO、重传，使用 WebRTC getStats 查看 ICE 候选、RTT 和数据通道统计。
2. 短时丢包、遮挡手柄、离开视野、头显休眠、断网、重新连接、会话切换以及机器人反馈断开。检查代际变化、序号、旧样本丢弃、看门狗和重新接管。
3. 实际任务下的 P50/P95/P99 采样年龄及控制周期、连续遥操 15–30 分钟。接入相机视频和异步数采后复测，必要时限制视频码率。
4. 移动底盘、机械臂及夹爪停机和恢复动作分别测试，尤其注意无线失联时底层控制器是否继续执行最后速度或目标。

终端日志快速定位：

| 日志 | 含义 |
|---|---|
| WebRTC UDP data channel ready | ICE/DTLS/SCTP 已建立，接下来等待有效手柄姿态 |
| First valid VR pose received | 已接收并验证至少一帧手柄数据 |
| VR age bound ms None | 尚无当前有效帧，检查头显是否进入透视会话、是否存在会话冲突 |
| VR sample age bound exceeded | 采样时间戳过老，可能包含无线传输、重传或浏览器调度延迟 |
| VR packet gap | 两次有效帧之间的到达时间间隔超阈值 |
| VR tracking event | WebXR 原生追踪中断或 reference reset，查看详细原因 |
| CAN feedback lost / Joint tracking error | 机器人本地反馈问题，需要与网络传输问题分别处理 |
| JS Hz / missed | PiperX 实际 SDK 调用频率及调度跳过周期 |

