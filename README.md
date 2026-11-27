# Fusai Python SDK

Fusai STM32 运动协议的宿主侧 Python 客户端，对应协议 v2.2。协议 2.0 把控制拆成两条物理
串口链路：树莓派链路（Link.PI）只控制云台，蓝牙链路（Link.BT）控制底盘和五舵机机械臂。
每条链路使用一个独立的 `FusaiClient` 实例。SDK 面向树莓派、Windows 或任何带串口的主机，
不依赖 STM32 构建，也不会烧录固件。

线格式、命令集、仲裁规则和安全行为见 [../docs/protocol.md](../docs/protocol.md)。
本包只镜像这些字节，不发明私有命令。

## 环境要求

- Python 3.9 或更高版本
- [uv](https://docs.astral.sh/uv/)
- pyserial（由 uv 安装）

## 安装与测试

~~~bash
cd sdk
uv sync
uv run pytest
~~~

uv 会创建 `.venv` 和 `uv.lock`。协议编解码、客户端和标定辅助代码不需要串口设备即可导入；
测试使用内存传输。

## 快速开始

树莓派侧（云台）：

~~~python
from fusai_sdk import FusaiClient, Link

with FusaiClient("/dev/ttyAMA0", link=Link.PI, baudrate=115200) as robot:
    ready = robot.wait_ready(timeout=5.0)
    print("firmware", ready.version, "has_gimbal", ready.has_gimbal)

    robot.release()               # SET_MODE(0)，清空本链路序号基线
    robot.track_gimbal()          # SET_MODE(1)，运动权交给云台
    robot.set_target(100, 200)    # 1.00 度 pan，2.00 度 tilt
    status = robot.wait_gimbal_status(timeout=2.0)
    print(status.pan, status.tilt, status.owner_name)

    robot.release()
~~~

蓝牙侧（底盘，BLE 4.0 模块 `hc05V2.3_le`）：

~~~python
from fusai_sdk import BleTransport, FusaiClient, Link

with FusaiClient(
    transport=BleTransport("F0:72:D1:80:FB:EB"), link=Link.BT
) as chassis:
    ready = chassis.wait_ready(timeout=5.0)
    print("firmware", ready.version, "has_chassis", ready.has_chassis)

    chassis.release()
    chassis.set_velocity(300, 0, 0)
    status = chassis.wait_chassis_status(timeout=2.0)
    print(status.velocity_x, status.motion_state_name)
    chassis.stop_chassis()
~~~

## 机械臂（仅蓝牙）

协议 2.2 增加了 5 舵机机械臂（yaw, joint1, joint2, joint3, gripper），由 BT 链路独占
控制；在 PI 链路上调用 `set_arm_angles()` / `get_arm_positions()` /
`enter_arm_mode()` 会在写入前抛 `WrongLinkError`。

~~~python
from fusai_sdk import BleTransport, FusaiClient, Link

with FusaiClient(
    transport=BleTransport("F0:72:D1:80:FB:EB"),
    link=Link.BT,
    on_arm_status=lambda status: print("arm:", status.arm_state_name),
) as arm:
    arm.enter_arm_mode()             # SET_MODE(4)
    ack = arm.set_arm_angles(0, 100, -50, 20, 400)
    status = arm.get_arm_positions(timeout=1.0)
    print(status.arm_state_name, status.yaw, status.not_commanded, ack.clamped)

    arm.set_arm_angles(gripper=600)  # 其余四个沿用上次目标
    arm.exit_arm_mode()              # SET_MODE(0)，BT 上同时释放底盘
~~~

五个角度都是 int16。省略的参数沿用 SDK 记住的上次目标；在还没有任何已知目标时，首次
下发必须提供全部五个，否则抛 `ValueError`。`get_arm_positions()` 发送 GET_ARM_POSITIONS 并等待下一帧 ARM_STATUS；
ARM_STATUS 只在 GET 时发送，没有周期推送，因此任何新到的 ARM_STATUS 都是本次应答。
`wait_arm_status()` 与 `wait_gimbal_status()` 同形，缓存值在 `arm_status` 属性中。

进入臂模式要求 owner=NONE、底盘停、云台 IDLE 且到位，否则固件回 NACK_BUSY（抛
`BusyError`）。成功进入会重置固件和 SDK 的机械臂序号；已在臂模式时重复 `SET_MODE(4)`
是幂等 no-op，不重置序号。BT 上的 `release()` / `exit_arm_mode()` 同时复位底盘和机械臂
序号。

两个客户端各自打开时都会立即发送一帧 HEARTBEAT，并默认每 100 ms 启动一次心跳线程。
固件在收到某条链路的第一个心跳后才为该链路启动 500 ms 看门狗；从未连接过的链路不会
触发超时故障，所以只接蓝牙、暂时不接树莓派也能正常工作。

心跳丢失是分链路处理的：

- 树莓派链路超时：释放云台所有权、云台失能，底盘不受影响。
- 蓝牙链路超时：底盘按最大减速度停车，停稳后释放底盘所有权，云台不受影响。
- 只有显式 `SET_MODE(3)` 才会锁存全局急停。

`release()`（SET_MODE 0）会清除真实急停，因此绝不能在意外停车后自动调用。急停只在
操作者确认安全后由人工释放。

固件在每条链路启动时各发送一次 READY；如果主机比 STM32 晚启动，该链路的第一个
HEARTBEAT 会让固件补发一次 READY。若仍然超时，协议本身没有查询命令，应通过读取状态帧
确认链路是否存活。

## 自定义消息（PI ↔ 蓝牙）

`CUSTOM_MESSAGE(0x06)` 的 DATA 是 `[flag][body]`，body 最多 240 字节；固件把整帧
原样转发到另一条链路。flag 定义在 `CustomMessageFlag`：

- `LOG`（0x01）：UTF-8 文本，两个方向都允许；
- `PUZZLE_DETAIL`（0x02）：BT 发空 body 作为请求，PI 发迷宫 body 作为响应；
- `LINE_TRACK`（0x03）：BT → PI，body 固定 1 字节动作——`0x01` 开始循迹、
  `0x02` 急停循迹。PI 应把急停锁存到下一次 `START`，丢失的停止命令不能变成
  静默继续运动。

LOG 用 `send_log(text)` 发送，接收端用 `on_custom_message` 或
`wait_custom_message()`：

~~~python
from fusai_sdk import BleTransport, FusaiClient, Link

with FusaiClient(
    transport=BleTransport("F0:72:D1:80:FB:EB"),
    link=Link.BT,
    on_custom_message=lambda message: print("phone RX:", message.text),
) as phone:
    with FusaiClient("/dev/ttyAMA0", link=Link.PI) as pi:
        pi.send_log("hello from Pi")
        print("phone got:", phone.wait_custom_message(timeout=5.0).text)

        phone.send_log("hello from phone")
        print("pi got:", pi.wait_custom_message(timeout=5.0).text)
~~~

PUZZLE_DETAIL 是请求/响应；下面两段分别跑在树莓派和手机上，需要同时保持打开：

~~~python
from fusai_sdk import PuzzleDetail, PuzzlePoint

maze = PuzzleDetail(
    box=(
        PuzzlePoint(0, 0),
        PuzzlePoint(639, 0),
        PuzzlePoint(639, 379),
        PuzzlePoint(0, 379),
    ),
    start=PuzzlePoint(20, 200),
    end=PuzzlePoint(600, 200),
    path=(PuzzlePoint(100, 200), PuzzlePoint(200, 100)),
)

# 树莓派：收到请求时返回迷宫详情（返回 None 表示不应答）
pi = FusaiClient("/dev/ttyAMA0", link=Link.PI, on_puzzle_request=lambda: maze)
pi.open()
print("ready:", pi.wait_ready(timeout=5.0).version)
# 应用主循环保持 pi 打开；退出时 pi.close()
~~~

~~~python
# 手机/蓝牙：请求并等待一帧响应
with FusaiClient(
    transport=BleTransport("F0:72:D1:80:FB:EB"),
    link=Link.BT,
) as phone:
    phone.request_puzzle_detail()
    detail = phone.wait_puzzle_detail(timeout=1.0)
    print(detail.start, detail.end, len(detail.path))
~~~

坐标范围 x=0..639、y=0..379，路径最多 40 个点；每个点 3 字节打包。
`CustomMessage.data` 是 body 原始字节；`.text` 按 UTF-8 解码，非法字节显示为
U+FFFD，不会让读线程抛异常。消息没有序号、ACK 和重传，目标链路发送队列满时丢弃。

循迹控制走同一套 `CUSTOM_MESSAGE` 中继。BT 侧发送，PI 侧用 `on_line_track`
接收类型化的动作：

~~~python
from fusai_sdk import FusaiClient, LineTrackAction, Link

# 树莓派：收到 START / EMERGENCY_STOP 后交给循迹控制循环
with FusaiClient(
    "/dev/ttyAMA0",
    link=Link.PI,
    on_line_track=lambda action: follower.request(action),
) as pi:
    print("ready:", pi.wait_ready(timeout=5.0).version)

# 蓝牙/手机：开始与急停（fire-and-forget，没有 ACK）
with FusaiClient(
    transport=BleTransport("F0:72:D1:80:FB:EB"),
    link=Link.BT,
) as phone:
    phone.start_line_tracking()           # LINE_TRACK(START)
    phone.emergency_stop_line_tracking()  # LINE_TRACK(EMERGENCY_STOP)
~~~

`on_line_track` 在读取线程上执行，应尽快返回；耗时工作交给自己的线程或队列。

## 示例

~~~bash
uv run python examples/basic_gimbal.py /dev/ttyAMA0 --pan 100 --tilt 200
uv run python examples/chassis_velocity.py F0:72:D1:80:FB:EB --vx 300 --duration 3
~~~

底盘示例会经 `SET_VELOCITY` 驱动四轮全向底盘：固件按运动学把 `vx/vy/wz` 解算成
A/B/C/D 四轮 RPM，每轮 10 ms PID 闭环。

## API 概览

~~~python
FusaiClient(
    port=None, *,
    transport=None,
    link=Link.PI,
    baudrate=115200,
    read_timeout=0.05,
    heartbeat_interval=0.1,
    auto_heartbeat=True,
    command_timeout=0.3,
    retries=2,
    resync_on_seq_lost=True,
    on_status=None,
    on_gimbal_status=None,
    on_chassis_status=None,
    on_arm_status=None,
    on_motor_status=None,
    on_custom_message=None,
    on_puzzle_detail=None,
    on_puzzle_request=None,
    on_line_track=None,
    on_ready=None,
    on_error=None,
)
~~~

`port` 和 `transport` 必须恰好提供一个。`link` 决定本客户端允许发送哪些命令：
`Link.PI` 允许云台命令，`Link.BT` 允许底盘命令；在错误的链路上调用命令会在写传输层之前
抛出 `WrongLinkError`。测试可以传入任何带 `open()`、`read(size)`、`write(data)`、
`close()` 的对象。BLE 链路用 `BleTransport(地址)`；它自动选择 FFE0/FFE1
（或 Nordic UART），处理 GATT notify 与 20 字节分块。

命令按链路划分：

| 方法 | 线上命令 | 链路 | 返回 |
| --- | --- | --- | --- |
| set_target(pan, tilt) | SET_TARGET | PI | Ack |
| set_delta(dpan, dtilt) | SET_DELTA | PI | Ack |
| set_target_stream(points) | SET_TARGET_STREAM | PI | Ack |
| set_velocity(vx, vy, omega) | SET_VELOCITY | BT | AckMotion |
| stop_chassis() | SET_VELOCITY(0,0,0) | BT | AckMotion |
| set_arm_angles(yaw, joint1, joint2, joint3, gripper) | SET_ARM_ANGLES | BT | Ack |
| get_arm_positions(timeout=None) | GET_ARM_POSITIONS | BT | ArmStatus |
| set_mode(0) | SET_MODE | PI 或 BT | Ack |
| set_mode(1) | SET_MODE | PI | Ack |
| set_mode(4) | SET_MODE | BT | Ack |
| release() | SET_MODE(0) | PI 或 BT | Ack |
| track_gimbal() | SET_MODE(1) | PI | Ack |
| enter_arm_mode() | SET_MODE(4) | BT | Ack |
| exit_arm_mode() | SET_MODE(0) | PI 或 BT | Ack |
| emergency_stop() | SET_MODE(3) | PI 或 BT | None，无 ACK |
| heartbeat() | HEARTBEAT | PI 或 BT | None |
| send_log(text) | CUSTOM_MESSAGE(LOG) | PI 或 BT | None，无 ACK |
| send_custom_message(flag, body) | CUSTOM_MESSAGE | PI 或 BT | None，无 ACK |
| request_puzzle_detail() | CUSTOM_MESSAGE(PUZZLE_DETAIL) | BT | None，无 ACK |
| start_line_tracking() | CUSTOM_MESSAGE(LINE_TRACK START) | BT | None，无 ACK |
| emergency_stop_line_tracking() | CUSTOM_MESSAGE(LINE_TRACK ESTOP) | BT | None，无 ACK |
| send_line_track(action) | CUSTOM_MESSAGE(LINE_TRACK) | BT | None，无 ACK |

`emergency_stop()` 绕过命令锁，因此不会排在正在等待回复的命令后面。它会让挂起命令抛出
`EmergencyStop`，并把本客户端记录的两个序号基线都标记为未知；在之后调用 `release()`
（SET_MODE 0）之前，固件会一直停留在 `ESTOP_FAULT`。绕过锁意味着急停帧可能在另一事务
等待回复时写入；那个事务随后会抛出 `EmergencyStop` 或超时。

`set_mode(0)` 只清空本链路在固件中的序号基线：PI 清云台序号，BT 清底盘序号。若当前
处于锁存的急停，任一链路的 `set_mode(0)` 都会全局清除急停并复位两个序号基线。

pan/tilt 是有符号 int16，单位 0.01 度。底盘速度分量是 int16，范围 -1000..1000，由固件
归一化。SET_DELTA 由固件按轴限幅到 ±80（0.80 度）。

状态访问：

- `status`：本链路最新状态帧，即 `GimbalStatus` 或 `ChassisStatus`，没有则为 None
- `gimbal_status` / `chassis_status`：分别取两种状态帧，没有则为 None
- `arm_status`：最新的 `ArmStatus` 或 None（只有 GET 回复时才更新）
- `motor_status`：最新的 MotorStatus 或 None（只有 BT 链路会收到）
- `custom_message`：最新的非 PUZZLE_DETAIL / LINE_TRACK 消息或 None
- `puzzle_detail`：最新的 PUZZLE_DETAIL 响应或 None（只有 BT 链路会收到）
- `ready`：最新的 Ready 或 None
- `link_error`：传输错误（如果有）
- `is_link_alive`：最近 2 秒内收到过帧时为真（GIMBAL_STATUS 最慢 1 Hz）
- `wait_ready(timeout)`
- `wait_status(predicate=None, timeout)`：等待本链路的状态帧
- `wait_gimbal_status(predicate=None, timeout)`
- `wait_chassis_status(predicate=None, timeout)`
- `wait_arm_status(predicate=None, timeout=5.0)`
- `wait_motor_status(timeout=5.0)`
- `wait_custom_message(timeout=5.0)`：等待调用之后收到的下一条非 PUZZLE 消息
- `wait_puzzle_detail(timeout=1.0)`：等待调用之后收到的下一条 PUZZLE_DETAIL 响应

`on_arm_status` 与 LOG 回调一样在读取线程上执行。LOG、`on_puzzle_detail` 和
`on_line_track` 也在读取线程上执行；`on_puzzle_request` 在独立 worker
线程上执行，因此可以花时间生成迷宫，不会阻塞状态帧和命令处理。回调抛出的异常会被
记录，不会向上传播。

## 序号规则与失败处理

云台命令、底盘速度命令和机械臂命令使用独立序号。命令使用下一个序号发送；只有收到被
接受的 ACK 或 ACK_MOTION 后 SDK 才推进计数器。忙和拒绝命令保留候选序号，与固件行为一致。

ACK 丢失是有歧义的：固件可能已经执行了命令。SDK 不会静默复用旧序号，以免把新的运动变成
重复帧。命令超时后：

- 后续云台运动抛出 `SequenceUnknownError`。用 `track_gimbal()` 或 `release()` 恢复，
  它们会清空固件云台序号基线。`track_gimbal()` 只重新同步序号，不会取消已经在动的目标
  或路径；取消云台运动要用 `release()`。
- 后续非零底盘运动抛出 `SequenceUnknownError`。用 `stop_chassis()` 恢复：它用新序号发送
  全零速度，不会被判定为重复帧；也可以用 `release()`。
- 后续机械臂运动抛出 `SequenceUnknownError`。用 `exit_arm_mode()` 或 `release()` 恢复，
  它们会清空固件机械臂序号基线；重新 `enter_arm_mode()` 只有在确实离开过臂模式时才重置。
- 全零速度仍然允许发送，并推进到新序号。

可选的 `resync_on_seq_lost` 行为是安全的，因为 `NACK_SEQ_LOST` 表示固件没有执行该命令；
SDK 采用固件期望的序号并有限重试（2 次）。如果应用想自己处理这个决策，可设
`resync_on_seq_lost=False`。

类型化异常：

- `WrongLinkError`：在 PI 链路上发底盘或机械臂命令，或在 BT 链路上发云台命令
- `BusyError`：云台命令被底盘占用或运动状态阻塞
- `SequenceLostError`：固件期望另一个序号
- `SequenceUnknownError`：超时导致序号基线不确定
- `EmergencyStop`：急停中断了当前挂起命令
- `CommandTimeout`：配置的重试次数内没有匹配回复
- `MotionRejected`：速度被 ACK 但未被接受，包括 motion_state=5 BUSY_REJECT
- `DeviceError`：固件 ERROR 帧，含 code 和 detail（包括 code 0x08 WRONG_LINK）
- `ProtocolError`：出站载荷格式错误或收到意外回复
- `ReadyTimeout` / `StatusTimeout`：状态等待超时
- `TransportError`：串口打开/读/写失败

请求/回复匹配规则：ACK、ACK_MOTION、NACK_BUSY 用命令和序号匹配；NACK_SEQ_LOST 和 ERROR
只用命令匹配。与当前挂起事务不匹配的迟到重复回复会被忽略。NACK_SEQ_LOST 和 ERROR 在线上
没有序号，因此同一命令的前一事务极晚到达的回复无法与当前事务区分。客户端串行化命令，且
序号恢复会在超时歧义后阻塞运动，从而缩小这个窗口；在高一层重试的应用仍应把超时命令的结果
视为未知。

## 标定与估计

协议 2.2 没有标定命令，也没有 STM32 Flash 持久化。Pi 负责观测、估计、验证和持久化；
STM32 负责实时执行器环路、限位和安全。

SDK 只提供可复用的宿主侧组件：

- `cross_targets(center_pan, center_tilt, pan_amplitude, tilt_amplitude)`：生成九个安全的
  十字激励路点。调用者在当前机构限位内选择幅值。
- `CalibrationSample`：成对的关节向量和观测向量。
- `JacobianEstimator`：用中心化最小二乘拟合“观测增量对关节增量”，给出残差 RMS 和
  Frobenius 条件数估计。

~~~python
from fusai_sdk import JacobianEstimator, cross_targets

points = cross_targets(0, 3000, 800, 800)
robot.set_target_stream(points)

estimator = JacobianEstimator()
# 对每个路点，在云台稳定后观测视觉特征：
# estimator.add((pan, tilt), observed_feature)
result = estimator.solve()
if result.residual_rms < 0.5 and result.condition_number < 1e6:
    publish_new_jacobian(result.matrix)
~~~

矩阵每行对应一个观测分量，每列对应一个关节分量。采样、特征提取、阈值选择、版本管理和
回滚到 last-known-good 雅可比仍属于应用职责。没有编码器的云台，actual 位置是固件模型值；
有意义的估计应使用外部视觉或其他独立传感器。

## 协议备注

- SOF 是 AA 55；EOF 是 0D；帧体中的 0xAA 转义为 AA 00。
- CRC 是 CRC-16/MODBUS，覆盖 LEN、CMD、DATA，低字节先发。
- LEN 计入 CMD 和 DATA，范围 1..242。
- SET_MODE(2) 和命令 0x11 保留，固件会拒绝。
- GIMBAL_STATUS（0x81）以 1 Hz 和状态变化时发往 PI；CHASSIS_STATUS（0x88）以 10 Hz 和
  状态变化时发往 BT；MOTOR_STATUS（0x87）以 10 Hz 只发往 BT。
- 两个状态帧都带两条链路的心跳位：PI_HEARTBEAT_OK / BT_HEARTBEAT_OK，
  以及 PI_LINK_LOST / BT_LINK_LOST。
- CUSTOM_MESSAGE（0x06）任一条链路发送，固件原样转发到另一条链路；DATA 为
  [flag][body]，body 最多 240 字节，没有 ACK。LOG 是 UTF-8 文本，PUZZLE_DETAIL
  是 BT→PI 请求 + PI→BT 迷宫响应（见 §4.9.2），LINE_TRACK 是 BT→PI 的
  1 字节循迹动作（START / EMERGENCY_STOP）。
- MOTOR_STATUS 的 `present_mask` 只有对应电机存在时才置位；当前固件为 0x0F，
  四轮都有编码器反馈。
- SET_ARM_ANGLES（0x07）DATA 为 seq(u8) + 5×int16（yaw, joint1, joint2, joint3,
  gripper），共 11 字节；GET_ARM_POSITIONS（0x08）DATA 为空。ARM_STATUS（0x89）DATA 为
  arm_state(u8) + owner(u8) + 5×int16 + error_count(u16) + flags(u8)，共 15 字节，只在
  GET 时发往 BT。
- 云台限位在 STM32 的 app_config.h 中，不在本 SDK 里。不要在宿主代码里硬编码另一份
  构建的限位。

## 开发

~~~bash
uv run pytest -q
uv run python -m compileall -q src tests
~~~

测试覆盖公开参考帧、转义与重同步、CRC 报警行为、消息布局、双链路命令隔离、序号恢复、
类型化 NACK 处理、fire-and-forget 急停、状态/电机/机械臂遥测回调、LOG/PUZZLE_DETAIL/
LINE_TRACK 编解码、40 点迷宫往返、机械臂省略参数与 GET 应答以及最小二乘辅助函数。
