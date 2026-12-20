# PiperX VR Teleop

使用 Quest 3S 右手柄遥操桌面 AgileX PiperX 机械臂。通过 WebXR 透视模式、USB ADB reverse、WebSocket 与官方 pyAgxArm SDK (SocketCAN) 实现单手六自由度控制。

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

在 Quest Browser 打开 `http://localhost:8765`，点击 Enter Passthrough。服务仅监听主机 loopback，USB 转发不依赖外部网络。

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

位置单位为米，收起关节角单位为度。默认工作空间为法兰位置范围，需按桌面、夹爪和工装尺寸调整。首次运动应保持低速并准备物理急停。控制器进行局部数值 IK 可达性检查，收起使用关节增量控制。当前未实现完整机械臂、桌面及障碍物碰撞检测；软件停止和反馈超时停止发送更新，不能代替硬件急停。

## 项目结构

- `piper_teleop/__main__.py` — WebSocket 服务、控制循环和命令行入口
- `piper_teleop/index.html` — Quest WebXR 实时输入
- `piper_teleop/control.py` — 标定、离合、位姿映射及速度限制
- `piper_teleop/robot.py` — 实机 SDK、反馈及模拟接口
- `piper_teleop/gripper.py` — Trigger 速度和力控制
- `piper_teleop/home.py` — 三击识别和收起控制
- `tests/` — 不连接硬件的单元测试

```bash
python -m pytest -q
```

## 后续工作

当前分支提供实机遥操。D405 RGB-D 数采及 LeRobot 数据导出尚待实现，Orin NX ARM64 实机部署尚待验证。核心遥操不依赖 ROS、Isaac Lab 或 GPU，Orin NX 可沿用 SocketCAN、ADB 和独立 Python 环境。
