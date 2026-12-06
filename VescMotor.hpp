#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: VESC 电调 CAN 扩展帧通用驱动（支持 SET_RPM / SET_CURRENT 与 STATUS 解码）/ Generic VESC extended-CAN ESC driver
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "can.hpp"
#include "latest_snapshot.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "timebase.hpp"

/**
 * @brief VESC 扩展 CAN 电调驱动配置参数。
 *        Configuration parameters for the VESC extended-CAN ESC driver.
 */
struct VescMotorParam
{
  uint8_t esc_id = 1U;      ///< VESC 控制器 ID（0..255） VESC ESC ID (0..255)
  int8_t dir = 1;           ///< 转向符号（+1 或 -1） Spin sign (+1 or -1)
  uint8_t pole_pairs = 7U;  ///< 电机极对数 Motor pole pairs
  float max_mech_rpm =
      10000.0f;  ///< 机械转速幅值上限（RPM） Max mechanical RPM magnitude
  uint32_t offline_timeout_ms =
      200U;  ///< 反馈离线超时阈值（ms） Feedback offline timeout threshold (ms)
};

/**
 * @brief VESC 无刷电调 29-bit 扩展 CAN 驱动：支持 SET_RPM / SET_CURRENT 下发
 *        与 STATUS1 状态反馈解码。
 *        29-bit extended-CAN driver for VESC brushless ESCs supporting SET_RPM /
 *        SET_CURRENT commands and STATUS1 feedback decoding.
 */
class VescMotor
{
 public:
  static constexpr uint32_t CAN_PACKET_SET_CURRENT =
      1U;  ///< 设置电流命令帧 ID SET_CURRENT command packet ID
  static constexpr uint32_t CAN_PACKET_SET_RPM =
      3U;  ///< 设置转速命令帧 ID SET_RPM command packet ID
  static constexpr uint32_t CAN_PACKET_STATUS =
      9U;  ///< 状态反馈帧 ID STATUS feedback packet ID

  using Param = VescMotorParam;  ///< 驱动参数配置别名 Driver configuration struct alias

  /**
   * @brief VESC 状态反馈结构体。
   *        Decoded VESC status feedback structure.
   */
  struct Feedback
  {
    int32_t erpm = 0;        ///< 原始电转速（eRPM） Raw electrical RPM
    float mech_rpm = 0.0f;   ///< 换算并应用方向后的机械转速（RPM） Signed mechanical RPM
    float current_a = 0.0f;  ///< 电机相电流（A） Motor phase current (A)
    float duty = 0.0f;       ///< 归一化占空比（-1..1） Normalized duty cycle (-1..1)
    bool online = false;     ///< 反馈是否在超时窗口内在线 Whether ESC feedback is online
  };

  /**
   * @brief 构造 VescMotor 并注册 STATUS1 扩展帧接收过滤器。
   *        Construct VescMotor and register the extended-CAN STATUS1 receive filter.
   *
   * @param can_bus 绑定的 CAN 总线外设引用。
   *                Bound CAN bus peripheral reference.
   * @param param 电调驱动配置参数。
   *              ESC driver configuration parameters.
   */
  VescMotor(LibXR::CAN& can_bus, const Param& param = {})
      : param_(param),
        can_(std::addressof(can_bus)),
        tx_rpm_id_((CAN_PACKET_SET_RPM << 8) | static_cast<uint32_t>(param.esc_id)),
        tx_curr_id_((CAN_PACKET_SET_CURRENT << 8) | static_cast<uint32_t>(param.esc_id)),
        rx_status_id_((CAN_PACKET_STATUS << 8) | static_cast<uint32_t>(param.esc_id))
  {
    auto rx_cb = LibXR::CAN::Callback::Create(
        [](bool in_isr, VescMotor* self, const LibXR::CAN::ClassicPack& pack)
        {
          UNUSED(in_isr);
          self->OnRxFrame(pack);
        },
        this);
    can_->Register(rx_cb, LibXR::CAN::Type::EXTENDED, LibXR::CAN::FilterMode::ID_RANGE,
                   rx_status_id_, rx_status_id_);
  }

  VescMotor(const VescMotor&) = delete;
  VescMotor& operator=(const VescMotor&) = delete;

  /**
   * @brief 设定目标机械转速（非有限值清零并按 `max_mech_rpm` 限幅）。
   *        Set target mechanical RPM (resets to 0 on non-finite input and clamps to
   *        `max_mech_rpm`).
   *
   * @param mech_rpm 目标机械转速（RPM）。
   *                 Target mechanical RPM.
   */
  void SetTargetRpm(float mech_rpm)
  {
    if (!std::isfinite(mech_rpm))
    {
      target_mech_rpm_ = 0.0f;
      return;
    }
    const float max_rpm = std::max(0.0f, param_.max_mech_rpm);
    target_mech_rpm_ = std::clamp(mech_rpm, -max_rpm, max_rpm);
  }

  /**
   * @brief 下发 `SET_RPM` 扩展 CAN 控制帧。
   *        Transmit a `SET_RPM` extended-CAN command frame.
   *
   * @return CAN 发送队列入队错误码。
   *         CAN transmit enqueue `ErrorCode`.
   */
  LibXR::ErrorCode Send()
  {
    const float max_rpm = std::max(0.0f, param_.max_mech_rpm);
    const float dir = (param_.dir < 0) ? -1.0f : 1.0f;
    const uint8_t pp = (param_.pole_pairs == 0U) ? 1U : param_.pole_pairs;
    const float clamped_rpm = std::clamp(target_mech_rpm_, -max_rpm, max_rpm);
    const float erpm_f = clamped_rpm * dir * static_cast<float>(pp);
    const float erpm_max = max_rpm * static_cast<float>(pp);
    const int32_t erpm_cmd =
        static_cast<int32_t>(std::lroundf(std::clamp(erpm_f, -erpm_max, erpm_max)));

    LibXR::CAN::ClassicPack pack{};
    pack.id = tx_rpm_id_;
    pack.type = LibXR::CAN::Type::EXTENDED;
    pack.dlc = 4U;
    EncodeBigEndianI32(erpm_cmd, pack.data);
    return can_->AddMessage(pack);
  }

  /**
   * @brief 发送 0 mA 电流帧实现自由滑行/失能（区别于 0 eRPM 闭环制动）。
   *        Send a 0 mA `SET_CURRENT` command for freewheeling relax (distinct from
   *        0 eRPM closed-loop braking).
   *
   * @return CAN 发送队列入队错误码。
   *         CAN transmit enqueue `ErrorCode`.
   */
  LibXR::ErrorCode Relax()
  {
    target_mech_rpm_ = 0.0f;
    LibXR::CAN::ClassicPack pack{};
    pack.id = tx_curr_id_;
    pack.type = LibXR::CAN::Type::EXTENDED;
    pack.dlc = 4U;
    EncodeBigEndianI32(0, pack.data);
    return can_->AddMessage(pack);
  }

  /**
   * @brief 拉取最新 `STATUS1` 快照并更新在线超时状态（仅单控制线程调用）。
   *        Pull the latest `STATUS1` snapshot and update online state (must be called
   * from a single control thread).
   *
   * @return 在线返回 `ErrorCode::OK`，否则返回 `ErrorCode::NO_RESPONSE`。
   *         `ErrorCode::OK` when online, otherwise `ErrorCode::NO_RESPONSE`.
   */
  LibXR::ErrorCode Update()
  {
    TimedPack timed{};
    if (rx_snapshot_.LoadLatest(timed))
    {
      DecodeStatus(timed.pack);
      has_feedback_ = true;
      last_rx_us_ = timed.rx_us;
    }

    feedback_.online = IsOnline();
    return feedback_.online ? LibXR::ErrorCode::OK : LibXR::ErrorCode::NO_RESPONSE;
  }

  /**
   * @brief 查询最近一次反馈是否在 `offline_timeout_ms` 超时窗口内。
   *        Check whether the latest feedback is within `offline_timeout_ms`.
   *
   * @return `true` 表示在线，`false` 表示尚未收到反馈或已超时。
   *         `true` if online, `false` if no feedback was received or timed out.
   */
  bool IsOnline() const
  {
    if (!has_feedback_)
    {
      return false;
    }
    return (LibXR::Timebase::GetMicroseconds() - last_rx_us_).ToMillisecond() <=
           param_.offline_timeout_ms;
  }

  /**
   * @brief 获取最近解码的反馈结构体引用。
   *        Get a const reference to the latest decoded feedback structure.
   *
   * @return 反馈结构体常引用。
   *         Const reference to the `Feedback` structure.
   */
  const Feedback& GetFeedback() const { return feedback_; }

  /**
   * @brief 获取最近机械转速（RPM）。
   *        Get the latest signed mechanical RPM.
   *
   * @return 带方向的机械转速（RPM）。
   *         Signed mechanical speed in RPM.
   */
  float GetMechRpm() const { return feedback_.mech_rpm; }

  /**
   * @brief 获取原始电转速（eRPM）。
   *        Get the raw electrical RPM.
   *
   * @return 电转速（eRPM）。
   *         Raw electrical RPM.
   */
  int32_t GetErpm() const { return feedback_.erpm; }

  /**
   * @brief 获取最近电机相电流（A）。
   *        Get the latest motor phase current in amperes.
   *
   * @return 电机相电流（A）。
   *         Motor phase current (A).
   */
  float GetCurrentA() const { return feedback_.current_a; }

  /**
   * @brief 获取最近归一化占空比（-1..1）。
   *        Get the latest normalized duty cycle (-1..1).
   *
   * @return 归一化占空比。
   *         Normalized duty cycle.
   */
  float GetDuty() const { return feedback_.duty; }

  /**
   * @brief 获取当前目标机械转速（RPM）。
   *        Get the current target mechanical RPM.
   *
   * @return 目标机械转速（RPM）。
   *         Target mechanical RPM.
   */
  float GetTargetRpm() const { return target_mech_rpm_; }

  /**
   * @brief 监控周期空钩子，保留以适配统一模块接口。
   *        Empty periodic monitor hook kept for uniform module interface compatibility.
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 携带主机接收时间戳的 CAN 帧快照载荷。
   *        CAN frame snapshot payload bundled with its host receive timestamp.
   */
  struct TimedPack
  {
    LibXR::CAN::ClassicPack pack{};          ///< 经典 CAN 接收帧 Classic CAN RX frame
    LibXR::MicrosecondTimestamp rx_us = 0U;  ///< 接收时刻微秒时间戳 RX timestamp (us)
  };

  /**
   * @brief 将 32 位有符号整数按大端序编码到 4 字节缓冲区。
   *        Encode a signed 32-bit integer in big-endian byte order into a 4-byte buffer.
   *
   * @param val 待编码的 32 位有符号整数。
   *            Signed 32-bit integer to encode.
   * @param out 长度为 4 字节的输出缓冲区。
   *            4-byte output buffer.
   */
  static void EncodeBigEndianI32(int32_t val, uint8_t out[4])
  {
    const uint32_t u = static_cast<uint32_t>(val);
    out[0] = static_cast<uint8_t>((u >> 24) & 0xFFU);
    out[1] = static_cast<uint8_t>((u >> 16) & 0xFFU);
    out[2] = static_cast<uint8_t>((u >> 8) & 0xFFU);
    out[3] = static_cast<uint8_t>(u & 0xFFU);
  }

  /**
   * @brief CAN 接收回调处理函数，过滤 STATUS1 扩展帧并写入无锁最新快照。
   *        CAN RX callback handler that filters STATUS1 extended frames and stores them
   *        into the lock-free latest snapshot.
   *
   * @param pack 接收到的 CAN 报文。
   *             Received CAN frame.
   */
  void OnRxFrame(const LibXR::CAN::ClassicPack& pack)
  {
    if ((pack.type != LibXR::CAN::Type::EXTENDED) || (pack.id != rx_status_id_) ||
        (pack.dlc != 8U))
    {
      return;
    }
    TimedPack timed{};
    timed.pack = pack;
    timed.rx_us = LibXR::Timebase::GetMicroseconds();
    rx_snapshot_.Store(timed);
  }

  /**
   * @brief 解码 VESC `STATUS1` 8 字节载荷为电转速、机械转速、相电流与占空比。
   *        Decode an 8-byte VESC `STATUS1` payload into eRPM, mechanical RPM, current,
   *        and duty cycle.
   *
   * @param pack 已验证长度和 ID 的 `STATUS1` CAN 报文。
   *             Validated `STATUS1` CAN frame.
   */
  void DecodeStatus(const LibXR::CAN::ClassicPack& pack)
  {
    const uint8_t* d = pack.data;
    const uint32_t erpm_u =
        (static_cast<uint32_t>(d[0]) << 24) | (static_cast<uint32_t>(d[1]) << 16) |
        (static_cast<uint32_t>(d[2]) << 8) | static_cast<uint32_t>(d[3]);
    const int32_t erpm = static_cast<int32_t>(erpm_u);

    const uint16_t cur_u =
        static_cast<uint16_t>((static_cast<uint16_t>(d[4]) << 8) | d[5]);
    const int16_t cur_i = static_cast<int16_t>(cur_u);

    const uint16_t duty_u =
        static_cast<uint16_t>((static_cast<uint16_t>(d[6]) << 8) | d[7]);
    const int16_t duty_i = static_cast<int16_t>(duty_u);

    const float pp = static_cast<float>(param_.pole_pairs == 0U ? 1U : param_.pole_pairs);
    const float dir = (param_.dir < 0) ? -1.0f : 1.0f;

    feedback_.erpm = erpm;
    feedback_.mech_rpm = (static_cast<float>(erpm) / pp) * dir;
    feedback_.current_a = static_cast<float>(cur_i) / 10.0f;
    feedback_.duty = static_cast<float>(duty_i) / 1000.0f;
  }

  Param param_;            ///< 电调配置参数副本 Copy of ESC parameters
  LibXR::CAN* can_;        ///< 绑定的 CAN 总线指针 Bound CAN bus pointer
  uint32_t tx_rpm_id_;     ///< SET_RPM 扩展帧 ID Precomputed SET_RPM extended ID
  uint32_t tx_curr_id_;    ///< SET_CURRENT 扩展帧 ID Precomputed SET_CURRENT ID
  uint32_t rx_status_id_;  ///< STATUS1 扩展帧 ID Precomputed STATUS1 extended ID

  float target_mech_rpm_ = 0.0f;  ///< 目标机械转速（RPM） Target mechanical RPM
  Feedback feedback_{};           ///< 最近解码的反馈状态 Latest decoded feedback
  bool has_feedback_ =
      false;  ///< 是否已收到至少一次有效反馈 Whether feedback has been received
  LibXR::MicrosecondTimestamp last_rx_us_ =
      0U;  ///< 最近反馈的主机微秒时间戳 Last feedback RX timestamp (us)
  LibXR::LatestSnapshot<TimedPack> rx_snapshot_{
      TimedPack{}};  ///< ISR/线程间无锁最新帧快照 Lock-free latest RX snapshot
};
