# VescMotor

VESC 无刷电调 29-bit 扩展 CAN 驱动模块：转速与自由滑行下发及 STATUS1 反馈解码 / 29-bit extended-CAN driver Module for VESC brushless ESCs with RPM/freewheel control and STATUS1 feedback decoding

## 1. 模块作用 / Purpose

`VescMotor` 驱动运行 VESC 固件的无刷电调，构造时在绑定的 `LibXR::CAN` 总线上按 `esc_id` 注册 29-bit 扩展帧过滤器。模块提供带机械转速限幅与极对数换算的 `SET_RPM` 闭环控制、发送 0 mA 电流帧实现自由滑行的 `Relax()`，以及基于无锁 `LatestSnapshot` 的 `STATUS1` 反馈解码与在线超时检测。

`VescMotor` drives VESC-based brushless ESCs over 29-bit extended CAN frames and registers an ID-filtered callback on the bound `LibXR::CAN` bus using `esc_id`. It provides mechanical-to-electrical RPM command conversion (`SET_RPM`), zero-current freewheel commands (`Relax()`), and lock-free `LatestSnapshot` decoding of `STATUS1` feedback with online timeout supervision.

## 2. 控制路径与约定 / Control Paths and Conventions

### 2.1 CAN 扩展帧协议 / Extended CAN Wire Protocol

| 方向 | 29-bit 扩展 CAN ID | DLC | 数据布局 | 说明 |
| --- | --- | --- | --- | --- |
| 发送 | `(3 << 8) \| esc_id` | `4` | `int32_t` 大端电转速 (eRPM) | `CAN_PACKET_SET_RPM`，由 `Send()` 下发 |
| 发送 | `(1 << 8) \| esc_id` | `4` | `int32_t` 大端 `0` (mA) | `CAN_PACKET_SET_CURRENT = 0`，由 `Relax()` 下发实现自由滑行 |
| 接收 | `(9 << 8) \| esc_id` | `8` | `DATA[0..3]` eRPM、`DATA[4..5]` 电流 (`0.1 A`)、`DATA[6..7]` 占空比 (`0.001`) | `CAN_PACKET_STATUS` (`STATUS1`) 反馈帧 |

| Direction | 29-bit Extended CAN ID | DLC | Payload Layout | Notes |
| --- | --- | --- | --- | --- |
| TX | `(3 << 8) \| esc_id` | `4` | Big-endian `int32_t` eRPM | `CAN_PACKET_SET_RPM`, transmitted by `Send()` |
| TX | `(1 << 8) \| esc_id` | `4` | Big-endian `int32_t` `0` (mA) | `CAN_PACKET_SET_CURRENT = 0`, transmitted by `Relax()` for freewheeling |
| RX | `(9 << 8) \| esc_id` | `8` | `DATA[0..3]` eRPM, `DATA[4..5]` current (`0.1 A`), `DATA[6..7]` duty (`0.001`) | `CAN_PACKET_STATUS` (`STATUS1`) feedback frame |

### 2.2 控制与反馈路径 / Control and Feedback Paths

控制下发路径：`SetTargetRpm(mech_rpm)` 将非有限输入置零并按 `max_mech_rpm` 限幅；`Send()` 按 `erpm = mech_rpm * dir * pole_pairs` 换算并大端编码为 32 位有符号整数下发 `SET_RPM` 帧；`Relax()` 将 `target_mech_rpm_` 清零并下发 0 mA `SET_CURRENT` 帧以进入自由滑行状态。

反馈解码路径：`OnRxFrame()` 在 CAN 回调中过滤扩展帧 ID `(9 << 8) | esc_id` 与 DLC 8，连同主机微秒时间戳存入 `rx_snapshot_`。控制线程调用 `Update()` 拉取最新快照，按 `mech_rpm = (erpm / pole_pairs) * dir`、相电流 `0.1 A`、占空比 `0.001` 更新 `Feedback`，并根据 `offline_timeout_ms` 判定在线状态（在线返回 `ErrorCode::OK`，超时或尚未收到反馈返回 `ErrorCode::NO_RESPONSE`）。

Command path: `SetTargetRpm(mech_rpm)` resets non-finite inputs to zero and clamps to `max_mech_rpm`; `Send()` converts mechanical RPM to signed big-endian eRPM via `dir` and `pole_pairs` in a `SET_RPM` frame; `Relax()` zeros `target_mech_rpm_` and sends a `0 mA` `SET_CURRENT` frame to freewheel.

Feedback path: `OnRxFrame()` filters extended frames matching `(9 << 8) | esc_id` with DLC 8 and stores the packet plus microsecond timestamp into `rx_snapshot_`. `Update()` loads the latest snapshot from the control thread, computes `mech_rpm = (erpm / pole_pairs) * dir`, phase current (`0.1 A`), and duty cycle (`0.001`), and evaluates `offline_timeout_ms` (`ErrorCode::OK` when online, `ErrorCode::NO_RESPONSE` otherwise).

## 3. 构造接口 / Constructor

```cpp
VescMotor(LibXR::CAN& can_bus, const Param& param = {})
```

依赖：

- `can_bus`：`LibXR::CAN&`，绑定的 CAN 外设引用。

配置参数（`VescMotor::Param`）：

- `esc_id`：`uint8_t`，VESC 控制器节点 ID（`0..255`），默认 `1U`。
- `dir`：`int8_t`，机械转向符号（`+1` 或 `-1`），默认 `1`。
- `pole_pairs`：`uint8_t`，电机极对数，默认 `7U`。
- `max_mech_rpm`：`float`，机械转速指令幅值上限 (RPM)，默认 `10000.0f`。
- `offline_timeout_ms`：`uint32_t`，反馈在线超时阈值 (ms)，默认 `200U`。

Dependencies:

- `can_bus`: `LibXR::CAN&`, bound `LibXR::CAN` peripheral reference.

Configuration parameters (`VescMotor::Param`):

- `esc_id`: `uint8_t`, VESC controller node ID (`0..255`), default `1U`.
- `dir`: `int8_t`, mechanical spin sign (`+1` or `-1`), default `1`.
- `pole_pairs`: `uint8_t`, motor pole pairs, default `7U`.
- `max_mech_rpm`: `float`, maximum mechanical RPM magnitude, default `10000.0f`.
- `offline_timeout_ms`: `uint32_t`, feedback online timeout threshold (ms), default `200U`.

## 4. Topic

无 / None

## 5. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/VescMotor
    id: fric_0
    args:
      - can_bus: can3
      - param:
          esc_id: 1U
          dir: -1
          pole_pairs: 7U
          max_mech_rpm: 10000.0f
          offline_timeout_ms: 200U
```

## 6. 依赖与硬件 / Dependencies and Hardware

依赖模块：`LibXR`。

硬件与 BSP 要求：连接 VESC 电调的 CAN 总线外设，电调固件配置为发送 CAN `STATUS1` 反馈帧；`Update()` 与查询接口由单个控制线程调用。

Module dependency: `LibXR`.

Hardware and BSP requirements: a CAN bus peripheral wired to VESC ESCs configured to broadcast `STATUS1` frames; `Update()` and feedback getters are invoked from a single control thread.
