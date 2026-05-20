#ifndef __SWPDT_CONFIG_H__
#define __SWPDT_CONFIG_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ADC 采样通道数量。当前共采样 3 路模拟量。 */
#define SWPDT_ADC_CHANNEL_COUNT             3U
/* ADC DMA 缓冲区中的索引顺序，必须与 adc.c 中的 Rank 顺序保持一致。 */
#define SWPDT_ADC_INDEX_CURRENT             0U
#define SWPDT_ADC_INDEX_TEMPERATURE         1U
#define SWPDT_ADC_INDEX_VOLTAGE             2U

/* ADC 参考电压与 12 位满量程参数。 */
#define SWPDT_ADC_REFERENCE_MV             3300.0f
#define SWPDT_ADC_FULL_SCALE               4095.0f

/* 电压和电流传感器换算参数。 */
/* 电压采样经过分压后缩小约 95 倍。 */
#define SWPDT_VOLTAGE_DIVIDER_RATIO          95.0f
/* ACS722 零电流时输出电压，单位 mV。 */
#define SWPDT_CURRENT_ZERO_MV               330.0f
/* ACS722 灵敏度，单位 mV/A。 */
#define SWPDT_CURRENT_SENSITIVITY_MV_PER_A  264.0f

/* NTC 温度换算参数，采用常见 Beta 模型。 */
/* 与 NTC 串联的分压电阻阻值，单位欧姆。 */
#define SWPDT_NTC_SERIES_RESISTOR_OHMS     4700.0f
/* NTC 在 25 摄氏度时的阻值。 */
#define SWPDT_NTC_R25_OHMS                10000.0f
/* NTC Beta 系数。 */
#define SWPDT_NTC_BETA                    3950.0f
/* 25 摄氏度对应的绝对温度，单位开尔文。 */
#define SWPDT_NTC_T25_K                    298.15f

/* UART DMA 收发缓冲区及串口屏文本缓存大小。 */
#define SWPDT_UART1_RX_BUFFER_SIZE          128U
#define SWPDT_UART3_RX_BUFFER_SIZE          128U
#define SWPDT_UART1_TX_BUFFER_SIZE          128U
#define SWPDT_UART3_TX_BUFFER_SIZE          384U
#define SWPDT_HMI_LINE_BUFFER_SIZE           64U
#define SWPDT_TEXT_MAX_LEN                  48U

/* ADC 数字滤波参数。
 * 这里采用指数滑动平均：
 * 新滤波值 = (旧值 * (N - 1) + 当前采样) / N
 * N 越大，波动越小，但响应会越慢。
 */
/* 电流和电压更容易受瞬时纹波影响，因此窗口设得更大。 */
#define SWPDT_FILTER_WINDOW_CURRENT         16U
#define SWPDT_FILTER_WINDOW_VOLTAGE         16U
/* 温度变化本来较慢，但也不需要太“钝”，因此保留中等窗口。 */
#define SWPDT_FILTER_WINDOW_TEMPERATURE      8U

/* 应用层周期参数。 */
/* 上电后是否默认启动功率桥。 */
#define SWPDT_BOOT_START_ENABLED             0U
/* 向副边发送原边遥测数据的周期。 */
#define SWPDT_TELEMETRY_PERIOD_MS          200U
/* 刷新串口屏显示的周期。 */
#define SWPDT_HMI_REFRESH_PERIOD_MS        250U
/* 超过该时间未收到副边数据，则判定链路离线。 */
#define SWPDT_LINK_OFFLINE_TIMEOUT_MS     3000U

/* 串口屏默认页面编号。 */
#define SWPDT_HMI_PAGE_ID                    0U

/* 调试模式下，PB6 输出 20kHz、50% 占空比的 PWM，便于通信链路联调。 */
#define SWPDT_DEBUG_PWM_PRESCALER            0U
#define SWPDT_DEBUG_PWM_PERIOD            3599U
#define SWPDT_DEBUG_PWM_PULSE             1800U

/* 演示模式模拟数据参数。
 * 原边演示时不走真实功率传输，只在界面和通信里显示这些模拟值。 */
#define SWPDT_DEMO_PRIMARY_VOLTAGE_MV    30000L
#define SWPDT_DEMO_PRIMARY_CURRENT_MA     2540L
#define SWPDT_DEMO_SECONDARY_VOLTAGE_MV  33100L
#define SWPDT_DEMO_SECONDARY_CURRENT_MA   1750L
/* 电压和电流都允许在目标值附近做小幅波动，形成更自然的演示效果。 */
#define SWPDT_DEMO_VOLTAGE_JITTER_MV       100L
#define SWPDT_DEMO_CURRENT_JITTER_MA       100L
/* 演示数据多久刷新一次。 */
#define SWPDT_DEMO_UPDATE_PERIOD_MS        300U

#ifdef __cplusplus
}
#endif

#endif /* __SWPDT_CONFIG_H__ */
