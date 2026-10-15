# P500_ER3P_ws 模块关系图

基于本地 checkout 的工程地图。箭头表示调用、通信或数据流；各路径是否启用取决于配置与启动入口。

```text
P500_ER3P_ws
  |
  +-- 固定子模块 commit、Docker 配置、硬件 SDK、部署文档
  |
  +-- 在线运行：tidybot2
  |     |
  |     +-- 手机 / 手柄 / UArm
  |     |       |
  |     |       v
  |     |   policies.py：遥操作策略
  |     |       |
  |     +-------+
  |             v
  |          main.py
  |       组织观测、动作、记录
  |             |
  |             +-- RemotePolicy <--- ZMQ ---> 推理服务
  |             |                             |
  |             |                     diffusion_policy
  |             |                     模型 + checkpoint
  |             v
  |         real_env.py
  |             |
  |             +-- cameras.py <------------ 双相机
  |             |
  |             +-- RPC --> base_server.py
  |             |               |
  |             |               +-- UDP --> p500/docker_cmd_vel_server.py
  |             |                              |
  |             |                              +-- ROS1 /cmd_vel --> P500
  |             |
  |             +-- RPC --> arm_server.py
  |                             |
  |                             +-- 子进程 --> arm_bridge.cpp
  |                                              |
  |                                              +-- xCore C++ SDK --> ER3Pro
  |                                                                      |
  |                                                                      +-- 末端 RS485 --> Jodell
  |
  +-- 独立 UArm 采集路径
  |     |
  |     +-- tidybot2/record_lerobot_uarm_er3pro.py
  |             |
  |             +-- 启动/读取状态 --> uarm_er3pro_rt.cpp
  |             |                       ^
  |             |                       |
  |             |                  UArm 串口输入
  |             |
  |             |   uarm_er3pro_rt.cpp -- xCore C++ SDK --> ER3Pro / 夹爪
  |             |
  |             +-- 相机图像 + 状态/动作 --> LeRobot 数据集
  |
  +-- 离线数据与训练
  |     |
  |     +-- Episode 数据 --> HDF5 转换 -----------+
  |     |                                        |
  |     +-- LeRobot 数据 --> Zarr 转换 -----------+
  |                                              v
  |                              diffusion_policy 对应任务配置
  |                                  dataset --> workspace
  |                                              |
  |                                              v
  |                                       训练 checkpoint
  |                                              |
  |                                              +--> 在线推理服务
  |
  +-- LeRobot-Anything-U-Arm
        |
        +-- 主臂机械方案、舵机读取/归零工具
        +-- 可选 ROS 主从遥操作、录制与仿真路径
        `-- 当前 ER3Pro 主线直接读取串口，不必经过其 ROS 节点
```

## 图中接口的归属

- `arm_bridge.cpp` 和 `uarm_er3pro_rt.cpp` 位于 `src/xCoreSDK_cpp-v0.7.1/example/`，承担本工程的硬件集成职责。
- 推理服务入口包括 `src/tidybot2/policy_server.py`、`src/diffusion_policy/policy_server.py` 和 `src/diffusion_policy/policy_server_uarm_er3pro.py`，应与任务配置和 checkpoint 配套选择。
- HDF5 转换入口为 `src/tidybot2/convert_to_robomimic_hdf5.py`；Zarr 转换入口为 `src/diffusion_policy/diffusion_policy/scripts/lerobot_uarm_er3pro_to_zarr.py`。两条路径对应不同的数据适配和任务配置。
- `LeRobot-Anything-U-Arm` 子模块、Python `lerobot` 包和 LeRobot 数据格式是不同概念。
- 图中底盘与夹爪链路对应检查时的 `ros1_udp` 和 `rs485_epg` 配置；底盘后端提供的 `base_pose` 是软件对命令的积分估计，并非 P500 SLAM/里程计反馈。

## 分析时的版本基线

| 仓库 | 本地 checkout commit |
| --- | --- |
| P500_ER3P_ws | `22941b152d76c1af4422ce356f9a7a2ad88443d1` |
| src/tidybot2 | `0ff7068629df351f58fe9b2ac5508ba9db8898c2` |
| src/diffusion_policy | `eca0797fde09abb0a5022e4c7834307a35bccd1a` |
| src/LeRobot-Anything-U-Arm | `321de79bffb94eab8ba006e1390c6f67d609e0b6` |

分析时主仓库位于 `main`，三个子模块均处于 detached HEAD，且与主仓库记录的子模块提交一致。

## Part 1：启动流程与通信拓扑

以下表示 `main.py + RealEnv` 实机运行路径。Phone 遥操作和 `--teleop --uarm` 是不同的输入选择；使用远程策略时，GPU 推理服务参与运行。地址和端口是分析时的配置，不代表服务已经启动。

```text
Phone
  | HTTP(S) + Socket.IO，端口 5000
  | 遥操作输入 / 开始、结束、使能
  |
  |       UArm                         双相机
  |         | USB 串口                   | USB / V4L2
  |         | 主臂角度等输入               | 相机数据
  v         v                            v
+---------------- Jetson / 机器人控制 PC ------------------+
|                                                         |
|  main.py 进程                                           |
|  +---------------------------------------------------+  |
|  | 遥操作策略 / RemotePolicy                         |  |
|  | RealEnv：汇总观测、分发 action                     |  |
|  | 相机读取、数据记录                                 |  |
|  +------------+-------------------+------------------+  |
|               |                   |                     |
|       RPC :50000           RPC :50001                   |
|       v 底盘 action        v 机械臂/夹爪 action          |
|       ^ 底盘估计状态       ^ 机械臂/夹爪状态             |
|               |                   |                     |
|       base_server.py       arm_server.py                |
|               |                   |                     |
|       UDP :15000            stdin/stdout 管道           |
|       速度 vx vy wz         v 命令  ^ 状态              |
|               |                   |                     |
|               v              arm_bridge                 |
|  +------ ROS1 Docker ------+      |                     |
|  | docker_cmd_vel_server   |      | xCore SDK            |
|  | UDP -> ROS Twist        |      | 机器人网络通信        |
|  +------------+------------+      |                     |
|               |                   |                     |
+---------------+-------------------+---------------------+
                |                   |
         ROS1 /cmd_vel        控制命令 v ^ 硬件状态
                |                   |
                v                   v
               P500               ER3Pro


main.py 进程中的 RemotePolicy
        |
        | ZMQ over TCP -> 192.168.1.131:5555
        | 请求：obs = 相机图像（缩放、JPEG 编码）+ 机器人状态
        v
+---------------- GPU inference server -------------------+
| policy_server.py：接收观测，运行策略，返回 action        |
+----------------------+----------------------------------+
                       |
                       | ZMQ 响应：action 数据
                       v
             main.py -> RealEnv
                       |
                       +-- RPC 分别下发到底盘、机械臂服务
```

### 进程边界与部署位置

| 位置 | 程序/组件 | 职责 |
| --- | --- | --- |
| Jetson / 控制 PC | `main.py` | 组织观测、获取 action、执行与记录；`RealEnv`、`RemotePolicy` 是其中的对象，不是独立服务进程 |
| 同一控制电脑 | `base_server.py` | 通过 RPC 接收底盘目标，将其转换为速度，通过 UDP 发给 bridge |
| 同一控制电脑 | `arm_server.py` | 通过 RPC 提供状态和动作接口，经管道与 C++ bridge 通信 |
| 同一控制电脑 | `arm_bridge` 子进程 | 调用 xCore SDK 与 ER3Pro 通信 |
| 控制电脑内的 ROS1 Docker | `docker_cmd_vel_server.py` | 接收 UDP 速度消息，转换为 `geometry_msgs/Twist` 并发布 `/cmd_vel` |
| GPU 服务器，或具备运行条件的控制电脑 | 与任务匹配的 `policy_server.py` | 加载 checkpoint，接收观测，返回 action |

- 当前底盘和机械臂 RPC 地址分别为 `localhost:50000`、`localhost:50001`；UDP bridge 目标为 `127.0.0.1:15000`。
- Compose 设置 `network_mode: host`；上述本机 UDP 连接对应 README 的 Linux 控制机部署方式。
- 相机连接控制电脑，图像通过 ZMQ 随观测发送给 GPU；GPU 不直接读取控制电脑上的 USB 相机。
- 当前 `RemotePolicy` 使用 Phone 作为运行使能设备，因此 DP 执行时 Phone 仍可参与。
- 纯手动示教不需要 DP 推理服务。Phone 网页服务由对应策略在 `main.py` 进程内运行，不需要额外手动启动一个网页服务进程。
- 多进程允许硬件、推理和 ROS 接入分开运行，减少相互阻塞；跨进程通信也有开销。`main.py` 中获取观测、获取 action、下发 action 仍按顺序执行。

### RPC、UDP 与 ZMQ 的含义

| 名称 | 含义 | 本工程的用途 |
| --- | --- | --- |
| RPC | Remote Procedure Call，远程过程调用：像调用函数一样，请另一个进程执行方法并返回结果 | 通过 Python `multiprocessing.managers.BaseManager` 调用底盘、机械臂服务的 `get_state()`、`execute_action(...)` 等接口 |
| UDP | 一种数据报传输协议；此处发送 UTF-8 文本速度消息 | `base_server.py` 向 Docker bridge 发送 `vx vy wz`；bridge 再发布 ROS `/cmd_vel` |
| ZMQ / ZeroMQ | 消息通信库；本工程使用 REQ/REP 请求/响应模式，底层连接使用 TCP | `RemotePolicy` 发送 `{'obs': ...}`，策略服务返回 `{'action': ...}` |

RPC 是调用方式，ZMQ 是通信库，UDP 是传输协议，三者不是同一层面的概念。RPC 中的“远程”也可以指同一台电脑上的另一个进程。

```text
状态：ER3Pro -> C++ bridge -> arm_server -> RPC -> main -> ZMQ -> 策略服务
动作：策略服务 -> ZMQ -> main -> RPC -> arm_server -> C++ bridge -> ER3Pro
```

`RPC -> main -> ZMQ` 表示主循环先获取硬件状态，再将状态和相机图像组织成观测发送给策略服务。底盘/机械臂服务不会直接连接 DP。

UDP bridge 的默认超时为 0.2 秒：未及时收到有效命令时发布零速度。UDP 是控制程序与 bridge 之间的接口，不能据此认为 P500 本身必须通过 UDP 控制。

### 启动顺序

```text
准备设备与网络、编译机械臂 bridge、按 README 激活 P500
                         |
                         v
启动 ROS1 Docker，并在容器中启动 docker_cmd_vel_server.py
                         |
                         v
控制电脑启动 base_server.py、arm_server.py
两者没有必须互相等待的先后关系
                         |
                         v
若使用 DP，另行启动匹配 checkpoint 的策略服务
                         |
                         v
启动 main.py：连接服务、初始化环境、进入运行循环
                         |
                         v
通过对应输入开始/使能运行
```

- `main.py` 是主运行循环入口，不会自动启动底盘服务、机械臂服务、ROS1 Docker 或远程策略服务。
- `RealEnv` 请求创建远程 `Arm` 对象时，会触发 ER3Pro 后端初始化并启动 C++ bridge。Python 服务开始监听与硬件后端初始化完成是两个阶段。
- 当前 Compose 使用 `image: ros:noetic`，没有 `build:`，不会自动构建根目录的 Dockerfile。
- Compose 的 `command` 是 `/bin/bash`。启动容器后，还需要手动运行 UDP bridge。
- Docker 提供独立的 ROS Noetic 环境，便于与宿主机的 Python/Conda 环境分开部署；不能理解为 ROS1 在所有情况下都只能使用 Docker。
- 分析时 `.env` 中配置 `ROS_MASTER_URI=http://192.168.0.100:11311`、`ROS_IP=192.168.0.200`；宿主机未设置同名环境变量覆盖时，这些值替代 Compose 中的默认值。
- README 的部分工作目录描述与命令不一致：`python src/tidybot2/main.py` 应从工作区根目录执行；已经位于 `src/tidybot2` 时应写 `python main.py`。其他同类命令亦然。

### 独立 UArm 采集入口

`record_lerobot_uarm_er3pro.py` 使用另一条进程路径，应与上面的 `main.py` 路径分开理解：

```text
record_lerobot_uarm_er3pro.py 进程
    +-- 读取相机、保存数据
    `-- 启动 uarm_er3pro_rt 子进程并读取其状态
             +-- 直接读取 UArm 串口
             `-- 经 xCore SDK 控制 ER3Pro / 夹爪
```

这条独立采集路径不经过 `main.py -> arm_server.py -> arm_bridge` 链路。
