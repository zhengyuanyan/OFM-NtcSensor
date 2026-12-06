#include "NtcSensorModule.h"

#include "ModuleVersionCheck.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

NtcSensorModule openknxNtcSensorModule;

/* ============================================================================
 *  常量
 * ========================================================================== */

/// 采样周期（温度变化很慢，1 Hz 足够）
#define NTC_SAMPLE_INTERVAL_MS 1000

/// 每次采样的 ADC 样本数（取平均抑制噪声）
#define NTC_SAMPLES 8

/// ADC 分辨率（12 bit = adc_read() 原值）
#define NTC_ADC_MAX 4095.0f

/// 一阶低通系数：新值权重
#define NTC_FILTER_ALPHA 0.25f

/// 合理温度范围，超出即认为读数不可信
#define NTC_TEMP_MIN_C (-40.0f)
#define NTC_TEMP_MAX_C 150.0f

/// 分压读数贴边视为开路 / 短路（V）
#define NTC_RAIL_MARGIN_V 0.02f

/**
 * @brief 板级通道引脚表
 *
 * 只有 include/hardware.h 里定义了 OPENKNX_BPS_NTCn_PIN（且 >= 0）的通道才可用。
 * 引脚为 -1 表示该路未接，ETS 里也选不到。
 */
static const int8_t cNtcPins[NtcSensorModule::ChannelMax] = {
#ifdef OPENKNX_BPS_NTC1_PIN
    OPENKNX_BPS_NTC1_PIN,
#else
    -1,
#endif
#ifdef OPENKNX_BPS_NTC2_PIN
    OPENKNX_BPS_NTC2_PIN,
#else
    -1,
#endif
#ifdef OPENKNX_BPS_NTC3_PIN
    OPENKNX_BPS_NTC3_PIN,
#else
    -1,
#endif
#ifdef OPENKNX_BPS_NTC4_PIN
    OPENKNX_BPS_NTC4_PIN,
#else
    -1,
#endif
};

#ifndef OPENKNX_BPS_NTC_SERIES_OHM
    #define OPENKNX_BPS_NTC_SERIES_OHM 10000.0f
#endif
#ifndef OPENKNX_BPS_NTC_R25_OHM
    #define OPENKNX_BPS_NTC_R25_OHM 10000.0f
#endif
#ifndef OPENKNX_BPS_NTC_BETA
    #define OPENKNX_BPS_NTC_BETA 3950.0f
#endif
#ifndef OPENKNX_BPS_NTC_NOMINAL_C
    #define OPENKNX_BPS_NTC_NOMINAL_C 25.0f
#endif
#ifndef OPENKNX_BPS_NTC_VREF_MV
    #define OPENKNX_BPS_NTC_VREF_MV 3300
#endif
#ifndef OPENKNX_BPS_NTC_ON_LOW_SIDE
    #define OPENKNX_BPS_NTC_ON_LOW_SIDE 1
#endif
#ifndef OPENKNX_BPS_NTC_ALARM_C
    #define OPENKNX_BPS_NTC_ALARM_C 85.0f
#endif

/// ETS“周期性上报”的取值表（参数里存的是索引）
static const uint16_t cSendSeconds[] = {0, 10, 30, 60, 300, 900, 1800};
static const uint8_t cSendSecondCount = sizeof(cSendSeconds) / sizeof(cSendSeconds[0]);

/**
 * @brief 每路的温度通信对象（knxprod.h 里由 ETS 分配对象号）
 *
 * 对象始终存在（ETS 不能动态生成对象），没启用的通道不会发送。
 */
static const uint16_t cNtcKo[NtcSensorModule::ChannelMax] = {
#ifdef NTC_KoNtc1
    NTC_KoNtc1,
#else
    0xFFFF,
#endif
#ifdef NTC_KoNtc2
    NTC_KoNtc2,
#else
    0xFFFF,
#endif
#ifdef NTC_KoNtc3
    NTC_KoNtc3,
#else
    0xFFFF,
#endif
#ifdef NTC_KoNtc4
    NTC_KoNtc4,
#else
    0xFFFF,
#endif
};

/* ============================================================================
 *  模块基本信息
 * ========================================================================== */

const std::string NtcSensorModule::name()
{
    return "NtcSensor";
}

const std::string NtcSensorModule::version()
{
    return MODULE_NtcSensor_Version;
}

/* ============================================================================
 *  参数
 * ========================================================================== */

void NtcSensorModule::applyParameters(bool configured)
{
    // 板级可用路数：只有引脚有效的通道算数
    uint8_t available = 0;
    for (uint8_t i = 0; i < ChannelMax; i++)
        if (cNtcPins[i] >= 0)
            available++;
    _availableChannels = available;

    if (!configured)
    {
        // 没下载过 ETS 参数：把板上有的通道都开起来，阈值用板级默认值，
        // 但没有 ETS 就不往总线上发（避免未编程的设备乱发数据）
        _channelCount = available;
        _alarmC = OPENKNX_BPS_NTC_ALARM_C;
        _sendIntervalS = 0;
        return;
    }

    uint8_t channels = (uint8_t)ParamNTC_Channels;
    if (channels > available)
        channels = available;
    _channelCount = channels;

    _alarmC = (float)ParamNTC_AlarmC;
    if (_alarmC < 40.0f)
        _alarmC = 40.0f;
    if (_alarmC > 120.0f)
        _alarmC = 120.0f;

    uint8_t interval = (uint8_t)ParamNTC_SendInterval;
    if (interval >= cSendSecondCount)
        interval = 0;
    _sendIntervalS = cSendSeconds[interval];
    _sendTimer = 0; // 下一次 loop 立刻发一次
}

/* ============================================================================
 *  生命周期
 * ========================================================================== */

void NtcSensorModule::setup(bool configured)
{
    applyParameters(configured);

    // 12 bit 分辨率是全局设置（arduino-pico 的 analogReadResolution），
    // 本模块需要完整精度，读内部温度传感器的代码走 adc_read()，不受影响
    analogReadResolution(12);

    for (uint8_t i = 0; i < ChannelMax; i++)
    {
        _channelOk[i] = false;
        _firstSample[i] = true;
        _temperatureC[i] = 0.0f;
    }

    if (_channelCount > 0)
        sample();

    logInfoP("NTC: %u/%u channel(s) enabled, alarm %.0f C, pins %d/%d/%d/%d", _channelCount, _availableChannels,
             (double)_alarmC, (int)cNtcPins[0], (int)cNtcPins[1], (int)cNtcPins[2], (int)cNtcPins[3]);
}

void NtcSensorModule::loop(bool configured)
{
    if (_channelCount == 0)
        return;

    const uint32_t now = delayTimerInit();

    if (_sampleTimer != 0 && !delayCheck(_sampleTimer, NTC_SAMPLE_INTERVAL_MS))
        return;
    _sampleTimer = now;

    sample();

    // 周期性上报：上电后先发一次（_sendTimer == 0），之后按 ETS 周期
    if (_sendIntervalS > 0 && (_sendTimer == 0 || delayCheck(_sendTimer, (uint32_t)_sendIntervalS * 1000u)))
    {
        _sendTimer = now;
        sendTemperatures();
    }
}

/* ============================================================================
 *  采样
 * ========================================================================== */

void NtcSensorModule::sample()
{
    for (uint8_t i = 0; i < _channelCount; i++)
        sampleChannel(i);
}

void NtcSensorModule::sampleChannel(uint8_t channel)
{
    if (channel >= ChannelMax || cNtcPins[channel] < 0)
        return;

    uint32_t sum = 0;
    for (uint8_t i = 0; i < NTC_SAMPLES; i++)
        sum += (uint32_t)analogRead(cNtcPins[channel]);

    const float adc = (float)sum / (float)NTC_SAMPLES;
    const float vref = (float)OPENKNX_BPS_NTC_VREF_MV / 1000.0f;
    const float volts = adc * vref / NTC_ADC_MAX;

    // 读数贴边 = NTC 开路 / 短路，没有可信温度
    if (volts <= NTC_RAIL_MARGIN_V || volts >= vref - NTC_RAIL_MARGIN_V)
    {
        if (_channelOk[channel])
            logInfoP("NTC%u: out of range (%.2f V), channel marked invalid", (unsigned)(channel + 1), (double)volts);
        _channelOk[channel] = false;
        return;
    }

#if OPENKNX_BPS_NTC_ON_LOW_SIDE
    // VREF -- R --+-- NTC -- GND
    const float resistance = OPENKNX_BPS_NTC_SERIES_OHM * volts / (vref - volts);
#else
    // VREF -- NTC --+-- R -- GND
    const float resistance = OPENKNX_BPS_NTC_SERIES_OHM * (vref - volts) / volts;
#endif

    // Beta 方程：1/T = 1/T0 + ln(R/R0) / B
    const float invT = 1.0f / (OPENKNX_BPS_NTC_NOMINAL_C + 273.15f) +
                       logf(resistance / OPENKNX_BPS_NTC_R25_OHM) / OPENKNX_BPS_NTC_BETA;
    const float celsius = 1.0f / invT - 273.15f;

    if (celsius < NTC_TEMP_MIN_C || celsius > NTC_TEMP_MAX_C)
    {
        if (_channelOk[channel])
            logInfoP("NTC%u: %.1f C out of range, channel marked invalid", (unsigned)(channel + 1), (double)celsius);
        _channelOk[channel] = false;
        return;
    }

    if (!_channelOk[channel])
        logInfoP("NTC%u: %.1f C (GPIO%d)", (unsigned)(channel + 1), (double)celsius, (int)cNtcPins[channel]);

    _channelOk[channel] = true;
    // 一阶低通，避免屏幕上的数字跟着 ADC 噪声跳
    _temperatureC[channel] = _firstSample[channel] ? celsius
                                                   : (_temperatureC[channel] * (1.0f - NTC_FILTER_ALPHA) +
                                                      celsius * NTC_FILTER_ALPHA);
    _firstSample[channel] = false;
}

/* ============================================================================
 *  上报
 * ========================================================================== */

void NtcSensorModule::sendTemperatures()
{
    for (uint8_t i = 0; i < _channelCount && i < ChannelMax; i++)
    {
        // 无效读数（开路 / 短路）不发，保留总线上最后一次有效值
        if (!_channelOk[i] || cNtcKo[i] == 0xFFFF)
            continue;

        knx.getGroupObject(cNtcKo[i]).value(_temperatureC[i], DPT_Value_Temp);
    }
}

/* ============================================================================
 *  只读接口
 * ========================================================================== */

int8_t NtcSensorModule::channelPin(uint8_t channel) const
{
    return (channel < ChannelMax) ? cNtcPins[channel] : -1;
}

bool NtcSensorModule::channelOk(uint8_t channel) const
{
    return (channel < _channelCount) && _channelOk[channel];
}

float NtcSensorModule::temperature(uint8_t channel) const
{
    return (channel < ChannelMax) ? _temperatureC[channel] : 0.0f;
}

bool NtcSensorModule::channelAlarm(uint8_t channel) const
{
    return channelOk(channel) && _temperatureC[channel] >= _alarmC;
}

uint8_t NtcSensorModule::alarmMask() const
{
    uint8_t mask = 0;
    for (uint8_t i = 0; i < _channelCount; i++)
        if (channelAlarm(i))
            mask |= (uint8_t)(1u << i);
    return mask;
}

float NtcSensorModule::maxTemperature(bool *ok) const
{
    float maximum = 0.0f;
    bool found = false;

    for (uint8_t i = 0; i < _channelCount; i++)
    {
        if (!_channelOk[i])
            continue;
        if (!found || _temperatureC[i] > maximum)
        {
            maximum = _temperatureC[i];
            found = true;
        }
    }

    if (ok != nullptr)
        *ok = found;
    return maximum;
}

/* ============================================================================
 *  控制台
 * ========================================================================== */

void NtcSensorModule::showInformations()
{
    logInfoP("NTC: %u/%u channel(s) enabled, alarm %.0f C, cyclic report %us", _channelCount, _availableChannels,
             (double)_alarmC, (unsigned)_sendIntervalS);

    for (uint8_t i = 0; i < _channelCount; i++)
    {
        logInfoP("NTC%u: GPIO%d, %.1f C%s", (unsigned)(i + 1), (int)cNtcPins[i], (double)_temperatureC[i],
                 _channelOk[i] ? "" : " (invalid)");
    }
    for (uint8_t i = _channelCount; i < _availableChannels; i++)
    {
        logInfoP("NTC%u: GPIO%d, not enabled", (unsigned)(i + 1), (int)cNtcPins[i]);
    }
}

void NtcSensorModule::showHelp()
{
    openknx.console.printHelpLine("ntc", "显示 NTC 温度检测模块的帮助");
    openknx.console.printHelpLine("ntc info", "显示每路的引脚、温度与告警状态");
    openknx.console.printHelpLine("ntc sample", "立刻重新采样一次（不用等 1 s 周期）");
    openknx.console.printHelpLine("ntc send", "立刻把所有启用的通道上报到总线");
}

bool NtcSensorModule::processCommand(const std::string cmd, bool diagnoseKo)
{
    if (cmd.compare(0, 3, "ntc") != 0)
        return false;

    if (cmd.length() == 3)
    {
        showHelp();
        return true;
    }

    const std::string arguments = cmd.substr(4);

    if (arguments == "info" || arguments == "status")
    {
        showInformations();
        return true;
    }

    if (arguments == "sample")
    {
        sample();
        showInformations();
        return true;
    }

    if (arguments == "send")
    {
        sendTemperatures();
        logInfoP("NTC: %u value(s) sent", (unsigned)_channelCount);
        return true;
    }

    logInfoP("ntc: bad arguments");
    if (diagnoseKo)
        openknx.console.writeDiagenoseKo("ntc: bad arguments");

    showHelp();
    return true;
}