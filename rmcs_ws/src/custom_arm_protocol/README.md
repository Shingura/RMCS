# custom_arm_protocol

用于 7 轴自定义控制器与主机械臂之间通信的零依赖 C++23 header-only 二进制协议包（不依赖 ROS 或特定电机驱动，可直接被两端仓库共用）。

## 1. 线格式总览

- **字节序**：所有多字节整数与 IEEE-754 32-bit `float` 统一采用 **小端（Little-Endian）**。
- **帧结构**：`8 字节通用帧头 + body_len 字节正文 + 2 字节 CRC16 校验尾`。
- **上行总长**：`8 + 32 + 2 = 42` 字节（远低于 `CustomControl` 的 60 字节上限，预留 18 字节余量）。
- **下行兼容**：通用帧头采用 `uint16_t body_len`，`encode_frame_envelope()` / `decode_frame_envelope()` 可直接复用于未来最多 300 字节的下行状态回传（`MsgType::kDownlinkArmState = 0x02`）。

### 1.1 通用帧头（8 字节，上下行共用）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| `0..1` | 2 B | `magic` | `uint8_t[2]` | 固定 `'O', 'W'`（`0x4F, 0x57`） |
| `2` | 1 B | `version` | `uint8_t` | 协议版本，当前为 `1` |
| `3` | 1 B | `msg_type` | `uint8_t` | `0x01` = 上行控制指令；`0x02` = 预留给下行状态回传 |
| `4..5` | 2 B | `seq` | `uint16_t` | 递增包序号（小端），用于检测卡死/丢包 |
| `6..7` | 2 B | `body_len` | `uint16_t` | 正文字节数（小端） |

### 1.2 上行正文（`msg_type = 0x01`，32 字节）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| `8` | 1 B | `mode` | `uint8_t` | `0 = kIdle`（空闲不跟随），`1 = kJointSync`（7 轴同步） |
| `9` | 1 B | `reserved` | `uint8_t` | 发送填 `0`，接收忽略 |
| `10..11` | 2 B | `flags` | `uint16_t` | `bit 0`: `kEnable`；`bit 1`: `kEstop`；`bit 2`: `kGripperClosed`（`0`=张开，`1`=闭合）；`bit 3..15` 保留 |
| `12..39` | 28 B | `joint_angles[7]` | `float[7]` | 7 个关节角（`joint_1`~`joint_7`，不含 `big_yaw`），单位 **弧度 `rad`** |

### 1.3 校验尾（2 字节）

| 偏移 | 大小 | 字段 | 类型 | 说明 |
|---:|---:|---|---|---|
| `8 + body_len` | 2 B | `crc16` | `uint16_t` | **CRC-16/CCITT-FALSE**（多项式 `0x1021`，初值 `0xFFFF`，覆盖 Header + Body），小端存储 |

## 2. 使用注意事项

- **夹爪开关约定**：在 75 Hz 状态快照通道中，应在从臂本地完成按键消抖和状态切换，并在每一帧的 `flags::kGripperClosed` 位持续发送**期望状态（0/1）**，不要发送瞬时脉冲。
- **数据合法性**：`encode_uplink()` 与 `decode_uplink()` 均会拒绝 `NaN`/`Inf` 以及非法 `mode`。

## 3. 与 `rmcs_terminal_bridge` 对接示例

```cpp
#include <custom_arm_protocol/protocol.hpp>
#include <rmcs_terminal_bridge/types.hpp>

custom_arm_protocol::UplinkArmCommand cmd{};
cmd.mode = custom_arm_protocol::ControlMode::kJointSync;
cmd.set_enable(true);
cmd.set_gripper_closed(gripper_closed_);
cmd.joint_angles = {q1, q2, q3, q4, q5, q6, q7};

rmcs_terminal_bridge::CustomControlData msg{};
if (auto n = custom_arm_protocol::encode_uplink(cmd, seq_++, msg.data)) {
    msg.size = static_cast<std::uint16_t>(*n); // 42 bytes
    *terminal_custom_control_ = msg;
}
```

## 4. 主臂侧 `0x0311` 接收与安全状态机示例

主臂从图传串口解析出裁判系统帧 `command_id == 0x0311` 后，请按实际 `header.data_length` 传入字节切片（不要传零填充的定长数组），交给 `UplinkSessionGuard` 统一完成 CRC、乱序、看门狗和软接管对齐检查：

```cpp
#include <custom_arm_protocol/receiver_guard.hpp>

custom_arm_protocol::UplinkSessionGuard guard_;

// 收到 0x0311 时（data_length 应为 42）：
std::span<const std::byte> payload(frame_payload_ptr, header.data_length);
guard_.on_frame(payload, now_ns, current_master_joint_angles);

// 每个控制周期（如 1000 Hz）：
if (guard_.update(now_ns, current_master_joint_angles) == custom_arm_protocol::GuardState::kActive) {
    const auto& cmd = guard_.latest_frame()->command;
    // 使用 cmd.joint_angles[0..6] 与 cmd.gripper_closed()
} else {
    // kWaiting / kIdle / kEstop / kWaitingAlignment / kTimeout：保持安全位置或切出跟随
}
```

## 5. 本地测试

- **协议层 C++ 单元测试**：
  ```bash
  source /opt/ros/jazzy/setup.bash && cd /workspaces/RMCS/rmcs_ws
  colcon test --merge-install --packages-select custom_arm_protocol --event-handlers console_direct+
  colcon test-result --verbose --test-result-base build/custom_arm_protocol
  ```
- **UDS 全链路 + 异常工况纯软件测试**（需已构建 `custom_arm_protocol`、`rmcs_core` 与本地放置的 `rmcs_terminal_bridge`）：
  ```bash
  source /opt/ros/jazzy/setup.bash && source /workspaces/RMCS/rmcs_ws/install/setup.bash
  python3 /workspaces/RMCS/rmcs_ws/src/custom_arm_protocol/test/test_terminal_bridge_e2e.py -v
  ```
