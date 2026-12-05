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

struct VescMotorParam
{
  uint8_t esc_id = 1U;
  int8_t dir = 1;
  uint8_t pole_pairs = 7U;
  float max_mech_rpm = 10000.0f;
  uint32_t offline_timeout_ms = 200U;
};

/**
 * @brief VESC 无刷电调 29-bit 扩展 CAN 驱动。
 *        29-bit extended-CAN driver for VESC ESCs.
 */
class VescMotor
{
 public:
  static constexpr uint32_t CAN_PACKET_SET_CURRENT = 1U;
  static constexpr uint32_t CAN_PACKET_SET_RPM = 3U;
  static constexpr uint32_t CAN_PACKET_STATUS = 9U;

  using Param = VescMotorParam;

  struct Feedback
  {
    int32_t erpm = 0;
    float mech_rpm = 0.0f;
    float current_a = 0.0f;
    float duty = 0.0f;
    bool online = false;
  };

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
    can_->Register(rx_cb, LibXR::CAN::Type::EXTENDED,
                   LibXR::CAN::FilterMode::ID_RANGE, rx_status_id_, rx_status_id_);
  }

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
   * @brief 发送 0 mA 电流帧实现真实自由滑行/失能（区别于 0 eRPM 闭环制动）。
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

  bool IsOnline() const
  {
    if (!has_feedback_)
    {
      return false;
    }
    return (LibXR::Timebase::GetMicroseconds() - last_rx_us_).ToMillisecond() <=
           param_.offline_timeout_ms;
  }

  const Feedback& GetFeedback() const { return feedback_; }
  float GetMechRpm() const { return feedback_.mech_rpm; }
  int32_t GetErpm() const { return feedback_.erpm; }
  float GetCurrentA() const { return feedback_.current_a; }
  float GetDuty() const { return feedback_.duty; }
  float GetTargetRpm() const { return target_mech_rpm_; }

  void OnMonitor() {}

 private:
  struct TimedPack
  {
    LibXR::CAN::ClassicPack pack{};
    LibXR::MicrosecondTimestamp rx_us = 0U;
  };

  static void EncodeBigEndianI32(int32_t val, uint8_t out[4])
  {
    const uint32_t u = static_cast<uint32_t>(val);
    out[0] = static_cast<uint8_t>((u >> 24) & 0xFFU);
    out[1] = static_cast<uint8_t>((u >> 16) & 0xFFU);
    out[2] = static_cast<uint8_t>((u >> 8) & 0xFFU);
    out[3] = static_cast<uint8_t>(u & 0xFFU);
  }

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
    rx_snapshot_.Publish(timed);
  }

  void DecodeStatus(const LibXR::CAN::ClassicPack& pack)
  {
    const uint8_t* d = pack.data;
    const uint32_t erpm_u = (static_cast<uint32_t>(d[0]) << 24) |
                            (static_cast<uint32_t>(d[1]) << 16) |
                            (static_cast<uint32_t>(d[2]) << 8) |
                            static_cast<uint32_t>(d[3]);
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

  Param param_;
  LibXR::CAN* can_;
  uint32_t tx_rpm_id_;
  uint32_t tx_curr_id_;
  uint32_t rx_status_id_;

  float target_mech_rpm_ = 0.0f;
  Feedback feedback_{};
  bool has_feedback_ = false;
  LibXR::MicrosecondTimestamp last_rx_us_ = 0U;
  LibXR::LatestSnapshot<TimedPack> rx_snapshot_{TimedPack{}};
};
