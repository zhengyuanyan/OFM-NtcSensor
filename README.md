# OFM-NtcSensor

独立的多路 **NTC 温度检测**模块，用于 OpenKNX 设备。

* **1..4 路**，路数在 ETS 里选（`0` = 不使用）
* Beta 方程换算（默认 10 kΩ / B3950，3V3 分压，NTC 接 GND 侧）
* 每路每秒 8 次 ADC 取平均 + 一阶低通；开路 / 短路自动判无效
* 可设过温告警阈值（40..120 ℃），供显示 / 蜂鸣器等模块读取
* 每路一个 **DPT 9.001 温度对象**（随“NTC 路数”显示），可按任意秒数周期上报（0 = 不发送）
* 注意：ETS 的 `choose/when` 只支持单值 / `!=值` / `>值` / 空格分隔的值列表，
  **不能用区间**（`1-4` 会让 ETS 导入时报 `FormatException`）
* 不占用 I2C（只读本机 ADC）

## 硬件

引脚与分压参数都在项目的 `include/hardware.h` 里，本模块没有硬编码引脚：

```c
// 每路一个 ADC 引脚；-1 = 该路未接（ETS 里也选不到）
#define OPENKNX_BPS_NTC1_PIN        26
#define OPENKNX_BPS_NTC2_PIN        -1
#define OPENKNX_BPS_NTC3_PIN        -1
#define OPENKNX_BPS_NTC4_PIN        -1

// 分压参数（各路共用）：VREF -- R(series) --+-- NTC -- GND
#define OPENKNX_BPS_NTC_SERIES_OHM  10000.0f
#define OPENKNX_BPS_NTC_R25_OHM     10000.0f
#define OPENKNX_BPS_NTC_BETA        3950.0f
#define OPENKNX_BPS_NTC_NOMINAL_C   25.0f
#define OPENKNX_BPS_NTC_VREF_MV     3300
#define OPENKNX_BPS_NTC_ON_LOW_SIDE 1
#define OPENKNX_BPS_NTC_ALARM_C     85.0f   // 未下载 ETS 参数时的默认阈值
```

NTC 接在 3V3 侧、分压电阻接 GND 时，把 `OPENKNX_BPS_NTC_ON_LOW_SIDE` 改成 0。

`sensors.h` 不是必须的：只要项目里有上面这些宏，模块就能编译；
缺少某个宏时该通道按“未接”处理。

## 集成方法

1. 项目 `platformio.custom.ini` 里让 LDF 自动发现 `lib/OFM-NtcSensor`（无需额外配置），
   `lib/` 下用符号链接指向本仓库，并在 `dependencies.txt` 里登记：

   ```
   <hash> main lib/OFM-NtcSensor https://github.com/zhengyuanyan/OFM-NtcSensor.git
   ```

2. `src/main.cpp` 注册模块（**放在使用它的模块之前**，这样第一帧就有数据）：

   ```cpp
   #include "NtcSensorModule.h"
   openknx.addModule(3, openknxNtcSensorModule);
   ```

3. ETS 项目 xml 里登记模块：

   ```xml
   <op:define prefix="NTC"
              share="../lib/OFM-NtcSensor/src/NtcSensorModule.share.xml"
              ModuleType="23">
     <op:verify File="../lib/OFM-NtcSensor/library.json" ModuleVersion="%NTC_VerifyVersion%" />
   </op:define>
   ```

   并在 `<Project>.conf.xml` 里加 `<op:config name="%NTC_VerifyVersion%" value="0.1" />`。

## 给其它模块使用

```cpp
#if __has_include("NtcSensorModule.h")
    #include "NtcSensorModule.h"
#endif

...
#if OPENKNX_NTC_SENSOR_AVAILABLE
    const uint8_t count = openknxNtcSensorModule.channelCount();
    for (uint8_t i = 0; i < count; i++)
    {
        if (!openknxNtcSensorModule.channelOk(i))
            continue;
        const float celsius = openknxNtcSensorModule.temperature(i);
        const bool over = openknxNtcSensorModule.channelAlarm(i);
    }
    const float hottest = openknxNtcSensorModule.maxTemperature();
#endif
```

`OFM-PowerSupplyDisplay` 就是这样接的：温度监控页最多显示 4 路 NTC，
顶部大字显示最高温度，过温时背光不再因超时熄灭。

## 上报到 KNX

每路一个通信对象（`NTC1 温度` … `NTC4 温度`，**DPT 9.001**，2 字节浮点，℃）：

* 只发送参数里**启用**的路，没启用的对象在 ETS 里也不显示；
* 读数无效（开路 / 短路）的那一路本轮不发送，总线上保留最后一次有效值；
* `周期性上报` **直接输入秒数**（0 = 不发送，上限 65534）：上电后先发一次，
  之后按周期发送（默认 0，完全不占总线）。

## ETS 参数

一个通道 `NTC 温度检测`，3 个参数：

| 参数 | 说明 |
|---|---|
| NTC 路数 | 不使用 / 1 / 2 / 3 / 4 路；超过板级可用通道数时固件自动裁剪 |
| 过温告警阈值 | 40..120 ℃，默认 85 ℃，所有通道共用 |
| 周期性上报 | 直接输入秒数，0 = 不发送（建议 60 ~ 300） |

## 控制台命令

```
ntc            显示帮助
ntc info       每路的引脚、温度、是否有效、告警阈值与上报周期
ntc sample     立刻重新采样一次
ntc send       立刻把所有启用的通道上报到总线
```

## 文件结构

```
src/NtcSensorModule.{h,cpp}   模块：ETS 参数、采样与换算、周期上报、只读接口、控制台
src/NtcSensorModule.share.xml ETS 参数定义
src/ModuleVersionCheck.h      ETS 版本与 knxprod.h 的一致性检查
src/Baggages/Help_cn/         ETS 上下文帮助（中文）
```