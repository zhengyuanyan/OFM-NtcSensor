#pragma once

#include "OpenKNX.h"
#include "hardware.h"
#include "knxprod.h"

/* ============================================================================
 *  ETS 模块 "NTC 温度检测" (NtcSensor)
 * ----------------------------------------------------------------------------
 *  独立的多路 NTC 温度检测模块，任何 OpenKNX 设备都能用：
 *
 *    - 路数      : ETS 里选 0 / 1 / 2 / 3 / 4 路（最多 4 路）
 *                  实际可用的路数还会被板级引脚表限制：
 *                  只有 include/hardware.h 里定义了 OPENKNX_BPS_NTCn_PIN
 *                  （且 >= 0）的通道才会计数，未接的写 -1。
 *    - 换算      : Beta 方程（1/T = 1/T0 + ln(R/R0) / B），
 *                  分压参数见 OPENKNX_BPS_NTC_* 宏（10 kΩ / B3950、3V3 参考）
 *    - 采样      : 每路每秒采 8 次取平均，再做一阶低通；
 *                  ADC 贴边（NTC 开路 / 短路）时该路标记为"无效"
 *    - 过温告警  : ETS 里设阈值（40..120 ℃），超过即该路告警
 *
 *  本模块只读本机 ADC，不依赖任何其它模块，也不占用 I2C。
 *  显示 / 蜂鸣器等模块通过下面的只读接口取温度（可选依赖，见
 *  PowerSupplyDisplayModule 里的 __has_include("NtcSensorModule.h")）。
 * ========================================================================== */

/// 供别的模块用 __has_include 判断本模块是否存在
#define OPENKNX_NTC_SENSOR_AVAILABLE 1

class NtcSensorModule : public OpenKNX::Module
{
  public:
    /// 硬件支持的最大路数（ETS 的取值上限）
    static constexpr uint8_t ChannelMax = 4;

    const std::string name() override;
    const std::string version() override;

    void setup(bool configured) override;
    void loop(bool configured) override;

    bool processCommand(const std::string cmd, bool diagnoseKo) override;
    void showHelp() override;
    void showInformations() override;

    // ---- 只读接口（给显示 / 蜂鸣器等模块用）----
    /// ETS 选的路数（已被板级可用通道数裁剪）
    uint8_t channelCount() const { return _channelCount; }
    /// 板级实际可用的通道数（引脚 >= 0 的个数）
    uint8_t availableChannels() const { return _availableChannels; }

    /// 该路读数是否有效（false = 未启用 / 未接 / 开路短路）
    bool channelOk(uint8_t channel) const;
    /// 该路温度（℃）；无效时返回最后一次有效值（上电即无效则为 0）
    float temperature(uint8_t channel) const;
    /// 该路是否超过过温阈值
    bool channelAlarm(uint8_t channel) const;
    /// 所有有效通道里的最高温度；没有有效通道时 *ok = false
    float maxTemperature(bool *ok = nullptr) const;

    /// 过温告警位图（bit0 = 通道 1）
    uint8_t alarmMask() const;
    bool anyAlarm() const { return alarmMask() != 0; }
    /// ETS 设置的过温阈值（℃）
    float alarmThresholdC() const { return _alarmC; }

    /// 该路的 ADC 引脚，-1 = 未接
    int8_t channelPin(uint8_t channel) const;

    /// 周期性上报周期（秒），0 = 不发送
    uint16_t sendIntervalS() const { return _sendIntervalS; }

    /// 立刻把当前温度发到总线（控制台调试用）
    void sendTemperatures();

    /// 立刻采样一次（控制台调试用）
    void sample();

  private:
    uint8_t _availableChannels = 0;
    uint8_t _channelCount = 0;
    float _alarmC = 85.0f;
    uint16_t _sendIntervalS = 0;

    float _temperatureC[ChannelMax] = {0};
    bool _channelOk[ChannelMax] = {false};
    bool _firstSample[ChannelMax] = {true};

    uint32_t _sampleTimer = 0;
    uint32_t _sendTimer = 0;

    void applyParameters(bool configured);
    void sampleChannel(uint8_t channel);
};

extern NtcSensorModule openknxNtcSensorModule;