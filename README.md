# VescMotor

## 1. 模块作用 / Purpose

`VescMotor` 是面向 VESC 无刷电调的 29-bit 扩展 CAN 驱动模块，支持下发机械转速指令（自动换算极对数 `pole_pairs` 与转向 `dir` 为电转速 eRPM）、下发 0 mA 电流帧实现真实自由滑行（`Relax()`），并解码 STATUS1 扩展反馈帧以跟踪实际 RPM、电流、占空比及在线超时状态。

`VescMotor` drives brushless ESCs over 29-bit extended VESC CAN frames. It converts signed mechanical RPM targets to eRPM commands, supports zero-current freewheel `Relax()` frames distinct from zero-RPM braking, and decodes `CAN_PACKET_STATUS` feedback via lock-free `LatestSnapshot`.

## 2. 通信协议 / Wire Protocol

| 方向 / Direction | 29-bit 扩展 CAN ID | DLC | 数据布局 / Payload Layout | 说明 / Notes |
| --- | --- | --- | --- | --- |
| TX | `(3 << 8) \| esc_id` | `4` | `int32_t` 大端 eRPM | `SET_RPM` 指令 (`Send()`) |
| TX | `(1 << 8) \| esc_id` | `4` | `int32_t` 大端 `0` (mA) | `SET_CURRENT=0` 真实滑行 (`Relax()`) |
| RX | `(9 << 8) \| esc_id` | `8` | `DATA[0..3]` eRPM、`DATA[4..5]` 电流 (`0.1 A`)、`DATA[6..7]` 占空比 (`0.001`) | `STATUS1` 反馈解码 |

## 3. 构造接口 / Constructor

```cpp
VescMotor(LibXR::CAN& can_bus, const Param& param = {})
```

### 依赖参数 / Dependencies

- `can_bus` (`LibXR::CAN&`)：绑定的 CAN 外设引用。 / Bound `LibXR::CAN` bus reference.

### 配置参数 / Configuration Parameters (`Param`)

- `esc_id` (`uint8_t`, 默认 `1U`)：VESC CAN ID。 / VESC controller node ID.
- `dir` (`int8_t`, 默认 `1`)：机械正转符号 (`+1` / `-1`)。 / Spin direction sign (`+1` or `-1`).
- `pole_pairs` (`uint8_t`, 默认 `7U`)：电机极对数。 / Motor pole pairs.
- `max_mech_rpm` (`float`, 默认 `10000.0f`)：机械转速命令幅值上限 (RPM)。 / Max mechanical RPM magnitude.
- `offline_timeout_ms` (`uint32_t`, 默认 `200U`)：反馈超时阈值 (ms)。 / Offline timeout (ms).

## 4. Topic

无 / None。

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

- **模块依赖 / Module dependencies**：`LibXR`。
- **BSP 硬件要求 / BSP requirements**：连接 VESC 电调的 CAN 通道（需固件开启 CAN `STATUS1` 反馈），单控制线程调用 `Update()` 与查询接口。
