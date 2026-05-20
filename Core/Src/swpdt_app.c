#include "swpdt_app.h"

#include "adc.h"
#include "gpio.h"
#include "tim.h"
#include "stm32f1xx_hal_tim.h"
#include "stm32f1xx_hal_tim_ex.h"
#include "usart.h"
#include "swpdt_protocol.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 应用层总上下文。
 * 这里集中保存采样缓冲区、串口收发缓存、业务状态和周期任务时间戳，
 * 便于主循环和中断回调共享同一套状态。
 */
typedef struct
{
  /* 对外可见的业务运行状态。 */
  swpdt_app_state_t state;

  /* ADC DMA 原始数据和滤波后的结果。 */
  volatile uint16_t adc_dma_buffer[SWPDT_ADC_CHANNEL_COUNT];
  uint16_t adc_filtered[SWPDT_ADC_CHANNEL_COUNT];
  uint8_t adc_filter_ready;
  uint8_t adc_pending;

  /* 周期任务时间戳。 */
  uint32_t last_telemetry_ms;
  uint32_t last_hmi_refresh_ms;
  uint32_t last_secondary_rx_ms;

  /* USART1 负责与副边通信，带协议解析器。 */
  swpdt_parser_t uart1_parser;
  uint8_t uart1_rx_buffer[SWPDT_UART1_RX_BUFFER_SIZE];
  uint8_t uart3_rx_buffer[SWPDT_UART3_RX_BUFFER_SIZE];

  /* USART1 发送缓存。
   * 为避免“当前帧发送未完成时新帧覆盖缓存”，增加一个待发送挂起区。
   */
  uint8_t uart1_tx_buffer[SWPDT_UART1_TX_BUFFER_SIZE];
  uint8_t uart1_pending_buffer[SWPDT_UART1_TX_BUFFER_SIZE];
  uint16_t uart1_pending_length;
  uint8_t uart1_pending_valid;

  /* USART3 专门给串口屏发数据显示命令。 */
  uint8_t uart3_tx_buffer[SWPDT_UART3_TX_BUFFER_SIZE];

  /* UART DMA 发送忙标志。 */
  volatile uint8_t uart1_tx_busy;
  volatile uint8_t uart3_tx_busy;

  /* 串口屏接收文本命令时，先按一整行暂存。 */
  char hmi_line_buffer[SWPDT_HMI_LINE_BUFFER_SIZE];
  uint8_t hmi_line_length;

  /* 协议帧序号，自增使用。 */
  uint8_t sequence;

  /* 调试模式切换请求。
   * 为了避免在串口回调里直接重配 USART1/TIM4，
   * 这里先记录目标状态，再由主循环统一执行。 */
  uint8_t debug_request_pending;
  uint8_t debug_target_mode;

  /* 本地调试输出状态。
   * 1 表示 PB6 已切换为 20kHz PWM，
   * 0 表示 PB6 仍然作为 USART1_TX 使用。 */
  uint8_t debug_output_enabled;
  uint32_t last_demo_update_ms;
  uint32_t demo_prng;
  int16_t demo_primary_temperature_dc;
} swpdt_context_t;

static swpdt_context_t g_swpdt;
/* 调试模式专用的 TIM4 句柄，仅用于在 PB6 上输出 20kHz PWM。 */
static TIM_HandleTypeDef g_debug_tim4;

/* 内部辅助函数声明。 */
static void Swpdt_StartReception(UART_HandleTypeDef *huart, uint8_t *buffer, uint16_t size);
static void Swpdt_ProcessMeasurements(void);
static int32_t Swpdt_ConvertBusVoltageMv(uint16_t adc_value);
static int32_t Swpdt_ConvertCurrentMa(uint16_t adc_value);
static int16_t Swpdt_ConvertTemperatureDeciC(uint16_t adc_value);
static void Swpdt_SetBridgeState(uint8_t enabled);
static void Swpdt_SetDemoMode(uint8_t enable);
static void Swpdt_RequestDebugMode(uint8_t enable);
static void Swpdt_ApplyPendingDebugMode(void);
static void Swpdt_SetDebugMode(uint8_t enable);
static void Swpdt_StopUart1ForDebug(void);
static void Swpdt_RestoreUart1AfterDebug(void);
static void Swpdt_StartDebugPwmOutput(void);
static void Swpdt_StopDebugPwmOutput(void);
static void Swpdt_ProcessProtocolFrame(const swpdt_frame_t *frame);
static void Swpdt_ProcessHmiChunk(const uint8_t *data, uint16_t size);
static void Swpdt_ProcessHmiLine(char *line);
static void Swpdt_SendPrimaryTelemetry(void);
static void Swpdt_SendTextFrame(const char *text);
static void Swpdt_SendControlFrame(void);
static void Swpdt_SendHmiBootstrap(void);
static void Swpdt_RefreshHmi(void);
static uint8_t Swpdt_BuildStatusFlags(void);
static void Swpdt_UpdateDemoMeasurements(uint8_t force_update);
static int32_t Swpdt_GenerateDemoValue(int32_t center_value, int32_t jitter_range);
static const char *Swpdt_GetRunStateText(void);
static uint16_t Swpdt_AppendHmiCommand(uint8_t *buffer, uint16_t offset, uint16_t capacity, const char *command);
static uint16_t Swpdt_AppendHmiTextAssign(uint8_t *buffer,
                                          uint16_t offset,
                                          uint16_t capacity,
                                          const char *component,
                                          const char *value);
static uint8_t Swpdt_CopyPrintableText(char *destination,
                                       uint8_t destination_size,
                                       const uint8_t *source,
                                       uint16_t source_length);
static void Swpdt_SanitizeForHmi(const char *source, char *destination, uint16_t destination_size);
static void Swpdt_TrimAscii(char *text);
static void Swpdt_FormatVoltage(char *buffer, uint16_t buffer_size, int32_t millivolts);
static void Swpdt_FormatCurrent(char *buffer, uint16_t buffer_size, int32_t milliamps);
static void Swpdt_FormatTemperature(char *buffer, uint16_t buffer_size, int16_t deci_celsius);
static uint8_t Swpdt_IsTelemetryFrame(const uint8_t *frame, uint16_t length);
static void Swpdt_QueueOrSendUart1Frame(const uint8_t *frame, uint16_t length);
static void Swpdt_TrySendQueuedUart1Frame(void);
static uint16_t Swpdt_FilterAdcSample(uint16_t filtered, uint16_t sample, uint16_t window_size);

/* 应用初始化流程：
 * 1. 清空上下文
 * 2. 启动协议解析器
 * 3. 启动 ADC + DMA 连续采样
 * 4. 启动 USART1 / USART3 的 DMA + 空闲中断接收
 * 5. 设置全桥默认启停状态
 * 6. 给串口屏发送开机界面
 */
void App_Init(void)
{
  memset(&g_swpdt, 0, sizeof(g_swpdt));

  SwpdtParser_Init(&g_swpdt.uart1_parser);
  memcpy(g_swpdt.state.local_text, "--", 3U);
  memcpy(g_swpdt.state.remote_text, "--", 3U);
  g_swpdt.demo_prng = 0x13572468UL;

  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_swpdt.adc_dma_buffer, SWPDT_ADC_CHANNEL_COUNT);

  Swpdt_StartReception(&huart1, g_swpdt.uart1_rx_buffer, SWPDT_UART1_RX_BUFFER_SIZE);
  Swpdt_StartReception(&huart3, g_swpdt.uart3_rx_buffer, SWPDT_UART3_RX_BUFFER_SIZE);

  /* 原边遥测作为基准节拍，从当前时刻开始计时。 */
  g_swpdt.last_telemetry_ms = HAL_GetTick();

  Swpdt_SetBridgeState(SWPDT_BOOT_START_ENABLED);
  /* 若原边配置为上电即启动，则立刻把“已开始充电”的状态同步给副边。 */
  if (SWPDT_BOOT_START_ENABLED != 0U)
  {
    Swpdt_SendControlFrame();
  }
  Swpdt_SendHmiBootstrap();
  g_swpdt.last_hmi_refresh_ms = HAL_GetTick();
}

/* 主循环任务。
 * 这里全部采用非阻塞方式，根据系统时基周期执行不同业务。
 */
void App_Run(void)
{
  uint32_t now = HAL_GetTick();

  /* 如果串口屏请求切换调试模式，则统一在主循环里执行外设重配置。 */
  Swpdt_ApplyPendingDebugMode();

  /* ADC 完成标志由中断置位，主循环中再做实际计算。 */
  if (g_swpdt.adc_pending != 0U)
  {
    g_swpdt.adc_pending = 0U;
    Swpdt_ProcessMeasurements();
  }

  if (g_swpdt.state.demo_mode != 0U)
  {
    Swpdt_UpdateDemoMeasurements(0U);
  }

  /* 若前一帧因为 HAL 忙等原因没真正发出，这里持续补发挂起帧。 */
  if (g_swpdt.uart1_tx_busy == 0U)
  {
    Swpdt_TrySendQueuedUart1Frame();
  }

  /* 超时未收到副边数据时，认为链路离线。 */
  if ((g_swpdt.state.link_online != 0U) &&
      ((now - g_swpdt.last_secondary_rx_ms) > SWPDT_LINK_OFFLINE_TIMEOUT_MS))
  {
    g_swpdt.state.link_online = 0U;
  }

  /* 周期发送原边测量值。 */
  if ((now - g_swpdt.last_telemetry_ms) >= SWPDT_TELEMETRY_PERIOD_MS)
  {
    g_swpdt.last_telemetry_ms = now;
    Swpdt_SendPrimaryTelemetry();
  }

  /* 周期刷新串口屏显示。 */
  if ((now - g_swpdt.last_hmi_refresh_ms) >= SWPDT_HMI_REFRESH_PERIOD_MS)
  {
    g_swpdt.last_hmi_refresh_ms = now;
    Swpdt_RefreshHmi();
  }
}

/* ADC DMA 完成回调桥接。
 * 这里只置位标志，减少中断中计算量。
 */
void App_OnAdcDmaComplete(void)
{
  g_swpdt.adc_pending = 1U;
}

/* UART 接收事件处理入口。
 * USART1 对应原副边协议通信；
 * USART3 对应串口屏文本命令通信。
 */
void App_OnUartRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
  swpdt_frame_t frame;
  uint8_t frame_ready;

  if ((huart == NULL) || (size == 0U))
  {
    return;
  }

  if (huart == &huart1)
  {
    /* 先把新数据推入解析器，再循环取出已经完整的帧。 */
    frame_ready = (uint8_t)SwpdtParser_Push(&g_swpdt.uart1_parser,
                                            g_swpdt.uart1_rx_buffer,
                                            size,
                                            &frame);
    while (frame_ready != 0U)
    {
      Swpdt_ProcessProtocolFrame(&frame);
      frame_ready = (uint8_t)SwpdtParser_Push(&g_swpdt.uart1_parser, NULL, 0U, &frame);
    }

    /* 处理完成后立即重新挂起下一次接收。 */
    Swpdt_StartReception(&huart1, g_swpdt.uart1_rx_buffer, SWPDT_UART1_RX_BUFFER_SIZE);
  }
  else if (huart == &huart3)
  {
    /* 串口屏数据按可读 ASCII 命令进行解析。 */
    Swpdt_ProcessHmiChunk(g_swpdt.uart3_rx_buffer, size);
    Swpdt_StartReception(&huart3, g_swpdt.uart3_rx_buffer, SWPDT_UART3_RX_BUFFER_SIZE);
  }
}

/* UART DMA 发送完成回调桥接。 */
void App_OnUartTxComplete(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    /* 当前帧发完后，尝试补发挂起的下一帧。 */
    g_swpdt.uart1_tx_busy = 0U;
    Swpdt_TrySendQueuedUart1Frame();
  }
  else if (huart == &huart3)
  {
    g_swpdt.uart3_tx_busy = 0U;
  }
}

/* UART 出错处理。
 * 目标是尽快恢复 DMA 接收，避免串口卡死。
 */
void App_OnUartError(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    g_swpdt.uart1_tx_busy = 0U;
    Swpdt_StartReception(&huart1, g_swpdt.uart1_rx_buffer, SWPDT_UART1_RX_BUFFER_SIZE);
    /* 出错恢复后立刻重试挂起帧，减少“软件层假离线”。 */
    Swpdt_TrySendQueuedUart1Frame();
  }
  else if (huart == &huart3)
  {
    g_swpdt.uart3_tx_busy = 0U;
    Swpdt_StartReception(&huart3, g_swpdt.uart3_rx_buffer, SWPDT_UART3_RX_BUFFER_SIZE);
  }
}

/* 返回当前业务状态。 */
const swpdt_app_state_t *App_GetState(void)
{
  return &g_swpdt.state;
}

/* 启动基于空闲中断的 DMA 接收。
 * 关闭 DMA 半传输中断，避免产生无意义的中断频率。
 */
static void Swpdt_StartReception(UART_HandleTypeDef *huart, uint8_t *buffer, uint16_t size)
{
  if ((huart == NULL) || (buffer == NULL) || (size == 0U))
  {
    return;
  }

  if (HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, size) == HAL_OK)
  {
    if (huart->hdmarx != NULL)
    {
      __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    }
  }
}

/* 处理一轮最新 ADC 数据。
 * 这里采用分通道指数滑动平均滤波：
 * 电压、电流窗口更大，优先减小显示和通信时的波动；
 * 温度窗口稍小一些，兼顾平稳和响应速度。
 */
static void Swpdt_ProcessMeasurements(void)
{
  uint16_t current_sample = g_swpdt.adc_dma_buffer[SWPDT_ADC_INDEX_CURRENT];
  uint16_t temperature_sample = g_swpdt.adc_dma_buffer[SWPDT_ADC_INDEX_TEMPERATURE];
  uint16_t voltage_sample = g_swpdt.adc_dma_buffer[SWPDT_ADC_INDEX_VOLTAGE];

  if (g_swpdt.adc_filter_ready == 0U)
  {
    /* 第一次没有历史值，直接拿当前采样初始化。 */
    g_swpdt.adc_filtered[SWPDT_ADC_INDEX_CURRENT] = current_sample;
    g_swpdt.adc_filtered[SWPDT_ADC_INDEX_TEMPERATURE] = temperature_sample;
    g_swpdt.adc_filtered[SWPDT_ADC_INDEX_VOLTAGE] = voltage_sample;
  }
  else
  {
    g_swpdt.adc_filtered[SWPDT_ADC_INDEX_CURRENT] =
      Swpdt_FilterAdcSample(g_swpdt.adc_filtered[SWPDT_ADC_INDEX_CURRENT],
                            current_sample,
                            SWPDT_FILTER_WINDOW_CURRENT);
    g_swpdt.adc_filtered[SWPDT_ADC_INDEX_TEMPERATURE] =
      Swpdt_FilterAdcSample(g_swpdt.adc_filtered[SWPDT_ADC_INDEX_TEMPERATURE],
                            temperature_sample,
                            SWPDT_FILTER_WINDOW_TEMPERATURE);
    g_swpdt.adc_filtered[SWPDT_ADC_INDEX_VOLTAGE] =
      Swpdt_FilterAdcSample(g_swpdt.adc_filtered[SWPDT_ADC_INDEX_VOLTAGE],
                            voltage_sample,
                            SWPDT_FILTER_WINDOW_VOLTAGE);
  }

  g_swpdt.adc_filter_ready = 1U;

  /* 按既定通道顺序把 ADC 值换算成真实物理量。 */
  g_swpdt.state.primary_current_ma = Swpdt_ConvertCurrentMa(g_swpdt.adc_filtered[SWPDT_ADC_INDEX_CURRENT]);
  g_swpdt.state.primary_temperature_dc = Swpdt_ConvertTemperatureDeciC(g_swpdt.adc_filtered[SWPDT_ADC_INDEX_TEMPERATURE]);
  g_swpdt.state.primary_voltage_mv = Swpdt_ConvertBusVoltageMv(g_swpdt.adc_filtered[SWPDT_ADC_INDEX_VOLTAGE]);

  if (g_swpdt.state.power_enabled == 0U)
  {
    g_swpdt.state.primary_voltage_mv = 0U;
    g_swpdt.state.primary_current_ma = 0U;
  }

  /* 演示模式下，ADC 仍继续采样，但界面和通信使用模拟数据。
   * 真实温度会在进入演示模式瞬间锁存，供副边固定显示。 */
  if (g_swpdt.state.demo_mode != 0U)
  {
    Swpdt_UpdateDemoMeasurements(1U);
  }
}

/* 单路 ADC 指数滑动平均滤波。
 * window_size 越大，输出越平稳，但响应越慢。
 */
static uint16_t Swpdt_FilterAdcSample(uint16_t filtered, uint16_t sample, uint16_t window_size)
{
  if (window_size <= 1U)
  {
    return sample;
  }

  return (uint16_t)(((uint32_t)filtered * (window_size - 1U) + sample) / window_size);
}

/* 电压换算：
 * 先把 ADC 数值换算成采样点电压，再乘以分压比还原成母线电压。
 */
static int32_t Swpdt_ConvertBusVoltageMv(uint16_t adc_value)
{
  float sense_mv = ((float)adc_value * SWPDT_ADC_REFERENCE_MV) / SWPDT_ADC_FULL_SCALE;
  float bus_mv = sense_mv * SWPDT_VOLTAGE_DIVIDER_RATIO;

  return (int32_t)(bus_mv + 0.5f);
}

/* 电流换算：
 * ACS722 输出围绕零点电压变化，因此要先减去零点，再按灵敏度换算成电流。
 */
static int32_t Swpdt_ConvertCurrentMa(uint16_t adc_value)
{
  float sense_mv = ((float)adc_value * SWPDT_ADC_REFERENCE_MV) / SWPDT_ADC_FULL_SCALE;
  float current_ma = ((sense_mv - SWPDT_CURRENT_ZERO_MV) * 1000.0f) / SWPDT_CURRENT_SENSITIVITY_MV_PER_A;

  if (current_ma >= 0.0f)
  {
    return (int32_t)(current_ma + 0.5f);
  }

  return (int32_t)(current_ma - 0.5f);
}

/* 温度换算：
 * 1. 由 ADC 电压反推 NTC 分压点电压
 * 2. 再反推出 NTC 阻值
 * 3. 最后通过 Beta 公式换算成摄氏度
 * 返回值单位为 0.1 摄氏度，方便整数通信与显示。
 */
static int16_t Swpdt_ConvertTemperatureDeciC(uint16_t adc_value)
{
  float ntc_mv;
  float resistance;
  float temperature_k;
  float temperature_c;
  float inverse_t;

  if ((adc_value == 0U) || (adc_value >= (uint16_t)SWPDT_ADC_FULL_SCALE))
  {
    return 0;
  }

  ntc_mv = ((float)adc_value * SWPDT_ADC_REFERENCE_MV) / SWPDT_ADC_FULL_SCALE;
  if ((ntc_mv <= 1.0f) || (ntc_mv >= (SWPDT_ADC_REFERENCE_MV - 1.0f)))
  {
    /* 太靠近电源轨时反推阻值会很不稳定，直接返回 0。 */
    return 0;
  }

  resistance = SWPDT_NTC_SERIES_RESISTOR_OHMS * ntc_mv / (SWPDT_ADC_REFERENCE_MV - ntc_mv);
  inverse_t = (1.0f / SWPDT_NTC_T25_K)
            + (logf(resistance / SWPDT_NTC_R25_OHMS) / SWPDT_NTC_BETA);
  temperature_k = 1.0f / inverse_t;
  temperature_c = temperature_k - 273.15f;

  if (temperature_c > 150.0f)
  {
    /* 防止异常值溢出显示范围。 */
    temperature_c = 150.0f;
  }
  else if (temperature_c < -40.0f)
  {
    temperature_c = -40.0f;
  }

  if (temperature_c >= 0.0f)
  {
    return (int16_t)(temperature_c * 10.0f + 0.5f);
  }

  return (int16_t)(temperature_c * 10.0f - 0.5f);
}

/* 设置全桥工作状态。
 * 这里默认把 TIM1 CH1/CH2 都设置为 50% 占空比，再控制启动或停止输出。
 */
static void Swpdt_SetBridgeState(uint8_t enabled)
{
  uint32_t autoreload = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
  uint32_t pulse = autoreload / 2U;

  /* 每次切换状态前，都重新确保比较值是 50% 占空比。 */
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pulse);

  /* 演示模式下只允许显示“充电中”，不允许真正打开 PWM。 */
  if ((enabled != 0U) && (g_swpdt.state.demo_mode == 0U))
  {
    HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_SET);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    g_swpdt.state.power_enabled = 1U;
    g_swpdt.state.pwm_enabled = 1U;
  }
  else if (enabled != 0U)
  {
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_SET);
    g_swpdt.state.power_enabled = 1U;
    g_swpdt.state.pwm_enabled = 0U;
    Swpdt_UpdateDemoMeasurements(1U);
  }
  else
  {
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_RESET);
    g_swpdt.state.power_enabled = 0U;
    g_swpdt.state.pwm_enabled = 0U;
    g_swpdt.state.primary_voltage_mv = 0U;
    g_swpdt.state.primary_current_ma = 0U;
    g_swpdt.state.secondary_voltage_mv = 0U;
    g_swpdt.state.secondary_current_ma = 0U;
    if (g_swpdt.state.demo_mode != 0U)
    {
      Swpdt_UpdateDemoMeasurements(1U);
    }
  }
}

/* 切换演示模式。
 * 进入演示模式时锁存当前温度，并立刻刷新一组模拟值；
 * 退出演示模式时恢复由真实测量值驱动显示。 */
static void Swpdt_SetDemoMode(uint8_t enable)
{
  uint8_t target_mode = (enable != 0U) ? 1U : 0U;

  if (g_swpdt.state.demo_mode == target_mode)
  {
    return;
  }

  if (target_mode != 0U)
  {
    uint8_t keep_charge_state = g_swpdt.state.power_enabled;

    g_swpdt.state.demo_mode = 1U;
    g_swpdt.demo_primary_temperature_dc = g_swpdt.state.primary_temperature_dc;
    g_swpdt.last_demo_update_ms = 0U;
    g_swpdt.state.power_enabled = keep_charge_state;
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    if (keep_charge_state != 0U)
    {
      HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_SET);
    }
    else
    {
      HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_RESET);
    }
    if (g_swpdt.state.power_enabled != 0U)
    {
      Swpdt_UpdateDemoMeasurements(1U);
    }
    else
    {
      g_swpdt.state.primary_voltage_mv = 0U;
      g_swpdt.state.primary_current_ma = 0U;
      g_swpdt.state.secondary_voltage_mv = 0U;
      g_swpdt.state.secondary_current_ma = 0U;
    }
    g_swpdt.state.pwm_enabled = 0U;
  }
  else
  {
    g_swpdt.state.demo_mode = 0U;
    g_swpdt.state.remote_demo_mode = 0U;
    if (g_swpdt.state.power_enabled != 0U)
    {
      HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_SET);
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
      g_swpdt.state.pwm_enabled = 1U;
    }
    else
    {
      HAL_GPIO_WritePin(Power_On_GPIO_Port, Power_On_Pin, GPIO_PIN_RESET);
      HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
      HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
      g_swpdt.state.pwm_enabled = 0U;
    }
    Swpdt_ProcessMeasurements();
  }
}

/* 请求切换调试模式。
 * 这里只记录目标状态，不直接重配外设，
 * 避免在串口接收回调里切换 USART1 / TIM4 造成状态混乱。 */
static void Swpdt_RequestDebugMode(uint8_t enable)
{
  g_swpdt.debug_target_mode = (enable != 0U) ? 1U : 0U;
  g_swpdt.debug_request_pending = 1U;
}

/* 在主循环中执行待处理的调试模式切换。 */
static void Swpdt_ApplyPendingDebugMode(void)
{
  if (g_swpdt.debug_request_pending == 0U)
  {
    return;
  }

  g_swpdt.debug_request_pending = 0U;
  Swpdt_SetDebugMode(g_swpdt.debug_target_mode);
}

/* 真正执行调试模式切换。
 * 开启调试模式时：
 * 1. 停止 USART1 收发与 DMA
 * 2. 取消 USART1 重映射
 * 3. 把 PB6 改为 TIM4_CH1 输出 20kHz PWM
 *
 * 退出调试模式时执行相反操作，恢复 USART1 通信。 */
static void Swpdt_SetDebugMode(uint8_t enable)
{
  uint8_t target_mode = (enable != 0U) ? 1U : 0U;

  if (g_swpdt.state.debug_mode == target_mode)
  {
    return;
  }

  if (target_mode != 0U)
  {
    Swpdt_StopUart1ForDebug();
    Swpdt_StartDebugPwmOutput();
    g_swpdt.state.debug_mode = 1U;
  }
  else
  {
    Swpdt_StopDebugPwmOutput();
    Swpdt_RestoreUart1AfterDebug();
    g_swpdt.state.debug_mode = 0U;
    /* 退出调试模式后，USART1 已恢复，可立即把最新状态同步给副边。 */
    Swpdt_SendControlFrame();
  }
}

/* 进入调试模式前，先把 USART1 的 DMA、发送、接收全部停下。 */
static void Swpdt_StopUart1ForDebug(void)
{
  /* 先停止 UART1 当前的 DMA 发送和 DMA 接收，避免切脚位时仍有外设活动。 */
  (void)HAL_UART_DMAStop(&huart1);
  (void)HAL_UART_AbortTransmit(&huart1);
  (void)HAL_UART_AbortReceive(&huart1);
  (void)HAL_UART_DeInit(&huart1);

  g_swpdt.uart1_tx_busy = 0U;
  g_swpdt.uart1_pending_valid = 0U;
}

/* 退出调试模式后，恢复 USART1 的重映射、GPIO、DMA 和 Idle 接收。 */
static void Swpdt_RestoreUart1AfterDebug(void)
{
  MX_USART1_UART_Init();
  SwpdtParser_Init(&g_swpdt.uart1_parser);
  Swpdt_StartReception(&huart1, g_swpdt.uart1_rx_buffer, SWPDT_UART1_RX_BUFFER_SIZE);
  g_swpdt.uart1_tx_busy = 0U;
  g_swpdt.uart1_pending_valid = 0U;
}

/* 配置 TIM4_CH1，在 PB6 上输出 20kHz、50% 占空比的 PWM。 */
static void Swpdt_StartDebugPwmOutput(void)
{
  GPIO_InitTypeDef gpio_init = {0};
  TIM_ClockConfigTypeDef clock_config = {0};
  TIM_MasterConfigTypeDef master_config = {0};
  TIM_OC_InitTypeDef oc_config = {0};

  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();

  /* 关闭 USART1 的 PB6/PB7 重映射，让 PB6 回到 TIM4_CH1 的默认功能。 */
  __HAL_AFIO_REMAP_USART1_DISABLE();

  gpio_init.Pin = Signal_Tx_Pin;
  gpio_init.Mode = GPIO_MODE_AF_PP;
  gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(Signal_Tx_GPIO_Port, &gpio_init);

  g_debug_tim4.Instance = TIM4;
  g_debug_tim4.Init.Prescaler = SWPDT_DEBUG_PWM_PRESCALER;
  g_debug_tim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  g_debug_tim4.Init.Period = SWPDT_DEBUG_PWM_PERIOD;
  g_debug_tim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  g_debug_tim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&g_debug_tim4) != HAL_OK)
  {
    Error_Handler();
  }

  clock_config.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&g_debug_tim4, &clock_config) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_PWM_Init(&g_debug_tim4) != HAL_OK)
  {
    Error_Handler();
  }

  master_config.MasterOutputTrigger = TIM_TRGO_RESET;
  master_config.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&g_debug_tim4, &master_config) != HAL_OK)
  {
    Error_Handler();
  }

  oc_config.OCMode = TIM_OCMODE_PWM1;
  oc_config.Pulse = SWPDT_DEBUG_PWM_PULSE;
  oc_config.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc_config.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&g_debug_tim4, &oc_config, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_PWM_Start(&g_debug_tim4, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  g_swpdt.debug_output_enabled = 1U;
}

/* 停止 TIM4_CH1 调试 PWM，并释放 PB6。 */
static void Swpdt_StopDebugPwmOutput(void)
{
  if (g_swpdt.debug_output_enabled != 0U)
  {
    (void)HAL_TIM_PWM_Stop(&g_debug_tim4, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_DeInit(&g_debug_tim4);
    (void)HAL_TIM_Base_DeInit(&g_debug_tim4);
  }

  __HAL_RCC_TIM4_CLK_DISABLE();
  HAL_GPIO_DeInit(Signal_Tx_GPIO_Port, Signal_Tx_Pin);
  g_swpdt.debug_output_enabled = 0U;
}

/* 处理一帧来自副边的协议数据。 */
static void Swpdt_ProcessProtocolFrame(const swpdt_frame_t *frame)
{
  if (frame == NULL)
  {
    return;
  }

  switch (frame->type)
  {
    case SWPDT_MSG_SECONDARY_TELEMETRY:
      /* 副边遥测负载定义：
       * [0..3]  电压 mV
       * [4..7]  电流 mA
       * [8..9]  温度 0.1 摄氏度
       * [10..11] 预留状态位
       */
      if (frame->payload_length >= 12U)
      {
        g_swpdt.state.secondary_voltage_mv = SwpdtProtocol_ReadI32LE(&frame->payload[0]);
        g_swpdt.state.secondary_current_ma = SwpdtProtocol_ReadI32LE(&frame->payload[4]);
        g_swpdt.state.secondary_temperature_dc = SwpdtProtocol_ReadI16LE(&frame->payload[8]);
        {
          uint16_t status_flags = SwpdtProtocol_ReadU16LE(&frame->payload[10]);
          g_swpdt.state.remote_debug_mode =
            ((status_flags & SWPDT_CONTROL_FLAG_DEBUG_MODE) != 0U) ? 1U : 0U;
          g_swpdt.state.remote_demo_mode =
            ((status_flags & SWPDT_CONTROL_FLAG_DEMO_MODE) != 0U) ? 1U : 0U;
        }
        g_swpdt.state.link_online = 1U;
        g_swpdt.last_secondary_rx_ms = HAL_GetTick();
      }
      break;

    case SWPDT_MSG_TEXT:
      /* 文本消息主要用于显示副边串口屏输入内容。 */
      if (frame->payload_length > 0U)
      {
        (void)Swpdt_CopyPrintableText(g_swpdt.state.remote_text,
                                      SWPDT_TEXT_MAX_LEN,
                                      frame->payload,
                                      frame->payload_length);
      }
      else
      {
        memcpy(g_swpdt.state.remote_text, "--", 3U);
      }
      g_swpdt.state.link_online = 1U;
      g_swpdt.last_secondary_rx_ms = HAL_GetTick();
      break;

    case SWPDT_MSG_CONTROL:
      /* 控制帧除了功率控制外，也会携带副边当前的调试模式状态。 */
      if (frame->payload_length >= 1U)
      {
        g_swpdt.state.remote_debug_mode =
          ((frame->payload[0] & SWPDT_CONTROL_FLAG_DEBUG_MODE) != 0U) ? 1U : 0U;
        g_swpdt.state.remote_demo_mode =
          ((frame->payload[0] & SWPDT_CONTROL_FLAG_DEMO_MODE) != 0U) ? 1U : 0U;
        Swpdt_SetDemoMode((frame->payload[0] & SWPDT_CONTROL_FLAG_DEMO_MODE) != 0U);
        Swpdt_SetBridgeState((frame->payload[0] & SWPDT_CONTROL_FLAG_POWER_ENABLE) != 0U);
        g_swpdt.state.link_online = 1U;
        g_swpdt.last_secondary_rx_ms = HAL_GetTick();
        /* 原边执行完成后回传自己的实际状态，便于副边界面显示是否已开始充电。 */
        Swpdt_SendControlFrame();
      }
      break;

    default:
      break;
  }
}

/* 处理串口屏传来的一段原始数据。
 * 当前约定串口屏发送的是 ASCII 文本命令，例如：
 * TXT=abc
 * CTRL=1
 * CTRL=0
 * DEBUG=1
 * DEBUG=0
 * DEBUG=TOGGLE
 * DEMO=1
 * DEMO=0
 * DEMO=TOGGLE
 */
static void Swpdt_ProcessHmiChunk(const uint8_t *data, uint16_t size)
{
  uint16_t index;
  uint8_t current;

  if ((data == NULL) || (size == 0U))
  {
    return;
  }

  for (index = 0U; index < size; ++index)
  {
    current = data[index];

    /* USART HMI 常以 0xFF 0xFF 0xFF 结尾，这里直接忽略。 */
    if ((current == 0xFFU) || (current == '\r'))
    {
      continue;
    }

    /* 遇到换行，说明一条命令结束。 */
    if (current == '\n')
    {
      if (g_swpdt.hmi_line_length > 0U)
      {
        g_swpdt.hmi_line_buffer[g_swpdt.hmi_line_length] = '\0';
        Swpdt_ProcessHmiLine(g_swpdt.hmi_line_buffer);
        g_swpdt.hmi_line_length = 0U;
      }
      continue;
    }

    /* 仅保留可打印 ASCII。 */
    if ((current < 0x20U) || (current > 0x7EU))
    {
      continue;
    }

    if (g_swpdt.hmi_line_length < (SWPDT_HMI_LINE_BUFFER_SIZE - 1U))
    {
      g_swpdt.hmi_line_buffer[g_swpdt.hmi_line_length++] = (char)current;
    }
  }

  /* 当前实现默认每次串口空闲收到的一块数据就是一条短命令，
   * 因此这里也会尝试直接收尾处理。
   */
  if (g_swpdt.hmi_line_length > 0U)
  {
    g_swpdt.hmi_line_buffer[g_swpdt.hmi_line_length] = '\0';
    Swpdt_ProcessHmiLine(g_swpdt.hmi_line_buffer);
    g_swpdt.hmi_line_length = 0U;
  }
}

/* 解析串口屏的一整行命令。 */
static void Swpdt_ProcessHmiLine(char *line)
{
  if (line == NULL)
  {
    return;
  }

  Swpdt_TrimAscii(line);
  if (line[0] == '\0')
  {
    return;
  }

  /* TXT= 开头表示键盘输入文本。 */
  if (strncmp(line, "TXT=", 4U) == 0)
  {
    (void)Swpdt_CopyPrintableText(g_swpdt.state.local_text,
                                  SWPDT_TEXT_MAX_LEN,
                                  (const uint8_t *)&line[4],
                                  (uint16_t)strlen(&line[4]));
    Swpdt_SendTextFrame(g_swpdt.state.local_text);
  }
  /* CTRL=1 表示启动功率桥，同时通知副边。 */
  else if (strcmp(line, "CTRL=1") == 0)
  {
    Swpdt_SetBridgeState(1U);
    Swpdt_SendControlFrame();
  }
  /* CTRL=0 表示关闭功率桥，同时通知副边。 */
  else if (strcmp(line, "CTRL=0") == 0)
  {
    Swpdt_SetBridgeState(0U);
    Swpdt_SendControlFrame();
  }
  /* DEMO=TOGGLE 让原边本地按钮也能切换整个系统的演示模式。 */
  else if (strcmp(line, "DEMO=TOGGLE") == 0)
  {
    uint8_t next_mode = (g_swpdt.state.demo_mode == 0U) ? 1U : 0U;
    Swpdt_SetDemoMode(next_mode);
    Swpdt_SendControlFrame();
  }
  /* DEMO=1 表示明确进入演示模式。 */
  else if (strcmp(line, "DEMO=1") == 0)
  {
    if (g_swpdt.state.demo_mode == 0U)
    {
      Swpdt_SetDemoMode(1U);
      Swpdt_SendControlFrame();
    }
  }
  /* DEMO=0 表示明确退出演示模式。 */
  else if (strcmp(line, "DEMO=0") == 0)
  {
    if (g_swpdt.state.demo_mode != 0U)
    {
      Swpdt_SetDemoMode(0U);
      Swpdt_SendControlFrame();
    }
  }
  /* DEBUG=TOGGLE 作为最直观的“切换调试模式”命令。
   * 按一次进入调试模式，再按一次退出调试模式。 */
  else if (strcmp(line, "DEBUG=TOGGLE") == 0)
  {
    uint8_t next_mode = (g_swpdt.state.debug_mode == 0U) ? 1U : 0U;

    /* 先把切换请求记下来，由主循环统一执行。 */
    Swpdt_RequestDebugMode(next_mode);

    /* 进入调试模式前，PB6 还是 USART1_TX，可先发一帧“即将进入 DEBUG”状态。
     * 退出调试模式则等 USART1 恢复后，由 Swpdt_SetDebugMode() 自动补发。 */
    if (next_mode != 0U)
    {
      Swpdt_SendControlFrame();
    }
  }
  /* DEBUG=1 表示明确进入调试模式。 */
  else if (strcmp(line, "DEBUG=1") == 0)
  {
    if (g_swpdt.state.debug_mode == 0U)
    {
      Swpdt_RequestDebugMode(1U);
      Swpdt_SendControlFrame();
    }
  }
  /* DEBUG=0 表示明确退出调试模式。 */
  else if (strcmp(line, "DEBUG=0") == 0)
  {
    if (g_swpdt.state.debug_mode != 0U)
    {
      Swpdt_RequestDebugMode(0U);
    }
  }
}

/* 发送原边遥测帧。
 * 负载定义：
 * [0..3]  原边电压 mV
 * [4..7]  原边电流 mA
 * [8..9]  原边温度 0.1 摄氏度
 * [10..11] 状态标志位
 */
static void Swpdt_SendPrimaryTelemetry(void)
{
  uint8_t payload[12];
  uint16_t frame_length;
  uint8_t frame_buffer[SWPDT_UART1_TX_BUFFER_SIZE];

  /* 调试模式下 PB6 已切换为 PWM 输出，USART1 暂停使用。 */
  if (g_swpdt.state.debug_mode != 0U)
  {
    return;
  }

  SwpdtProtocol_WriteI32LE(&payload[0], g_swpdt.state.primary_voltage_mv);
  SwpdtProtocol_WriteI32LE(&payload[4], g_swpdt.state.primary_current_ma);
  SwpdtProtocol_WriteI16LE(&payload[8], g_swpdt.state.primary_temperature_dc);
  SwpdtProtocol_WriteU16LE(&payload[10], Swpdt_BuildStatusFlags());

  frame_length = SwpdtProtocol_BuildFrame(SWPDT_MSG_PRIMARY_TELEMETRY,
                                          g_swpdt.sequence++,
                                          payload,
                                          sizeof(payload),
                                          frame_buffer,
                                          SWPDT_UART1_TX_BUFFER_SIZE);

  /* 遥测帧也统一走发送仲裁，避免在串口忙时被直接丢弃导致链路误判离线。 */
  if (frame_length > 0U)
  {
    Swpdt_QueueOrSendUart1Frame(frame_buffer, frame_length);
  }
}

/* 发送文本帧，把本地键盘输入内容转发给副边。 */
static void Swpdt_SendTextFrame(const char *text)
{
  uint8_t payload[SWPDT_TEXT_MAX_LEN];
  uint8_t payload_length;
  uint16_t frame_length;
  uint8_t frame_buffer[SWPDT_UART1_TX_BUFFER_SIZE];

  if (g_swpdt.state.debug_mode != 0U)
  {
    return;
  }

  payload_length = Swpdt_CopyPrintableText((char *)payload,
                                           SWPDT_TEXT_MAX_LEN,
                                           (const uint8_t *)text,
                                           (uint16_t)strlen(text));

  frame_length = SwpdtProtocol_BuildFrame(SWPDT_MSG_TEXT,
                                          g_swpdt.sequence++,
                                          payload,
                                          payload_length,
                                          frame_buffer,
                                          SWPDT_UART1_TX_BUFFER_SIZE);

  Swpdt_QueueOrSendUart1Frame(frame_buffer, frame_length);
}

/* 发送控制帧，把当前启停状态同步给副边。 */
static void Swpdt_SendControlFrame(void)
{
  uint8_t payload[1];
  uint16_t frame_length;
  uint8_t frame_buffer[SWPDT_UART1_TX_BUFFER_SIZE];

  /* 如果已经处于调试模式，PB6 正在输出 PWM，无法再经 USART1 发控制帧。 */
  if (g_swpdt.debug_output_enabled != 0U)
  {
    return;
  }

  payload[0] = Swpdt_BuildStatusFlags();
  frame_length = SwpdtProtocol_BuildFrame(SWPDT_MSG_CONTROL,
                                          g_swpdt.sequence++,
                                          payload,
                                          sizeof(payload),
                                          frame_buffer,
                                          SWPDT_UART1_TX_BUFFER_SIZE);

  Swpdt_QueueOrSendUart1Frame(frame_buffer, frame_length);
}

/* 串口屏开机初始化。
 * 这里会切到主页面，并给各控件先写入默认值。
 */
static void Swpdt_SendHmiBootstrap(void)
{
  uint16_t offset = 0U;

  if (g_swpdt.uart3_tx_busy != 0U)
  {
    return;
  }

  /* 主显示页编号当前固定为 0。 */
  offset = Swpdt_AppendHmiCommand(g_swpdt.uart3_tx_buffer,
                                  offset,
                                  SWPDT_UART3_TX_BUFFER_SIZE,
                                  "page 0");
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tLink",
                                     "BOOT");
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tRun",
                                     "INIT");
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tTxText",
                                     "--");
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tRxText",
                                     "--");
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tCmd",
                                     "");

  if (offset > 0U)
  {
    g_swpdt.uart3_tx_busy = 1U;
    if (HAL_UART_Transmit_DMA(&huart3, g_swpdt.uart3_tx_buffer, offset) != HAL_OK)
    {
      g_swpdt.uart3_tx_busy = 0U;
    }
  }
}

/* 刷新串口屏显示内容。
 * 采用“拼接多条文本赋值命令后一次性 DMA 发送”的方式，提高刷新效率。
 */
static void Swpdt_RefreshHmi(void)
{
  uint16_t offset = 0U;
  char text_buffer[24];

  if (g_swpdt.uart3_tx_busy != 0U)
  {
    return;
  }

  Swpdt_FormatVoltage(text_buffer, sizeof(text_buffer), g_swpdt.state.primary_voltage_mv);
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tPriV",
                                     text_buffer);

  Swpdt_FormatCurrent(text_buffer, sizeof(text_buffer), g_swpdt.state.primary_current_ma);
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tPriI",
                                     text_buffer);

  Swpdt_FormatTemperature(text_buffer, sizeof(text_buffer), g_swpdt.state.primary_temperature_dc);
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tPriT",
                                     text_buffer);

  if (g_swpdt.state.link_online != 0U)
  {
    /* 在线时显示副边实时数据。 */
    Swpdt_FormatVoltage(text_buffer, sizeof(text_buffer), g_swpdt.state.secondary_voltage_mv);
    offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                       offset,
                                       SWPDT_UART3_TX_BUFFER_SIZE,
                                       "tSecV",
                                       text_buffer);

    Swpdt_FormatCurrent(text_buffer, sizeof(text_buffer), g_swpdt.state.secondary_current_ma);
    offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                       offset,
                                       SWPDT_UART3_TX_BUFFER_SIZE,
                                       "tSecI",
                                       text_buffer);

    Swpdt_FormatTemperature(text_buffer, sizeof(text_buffer), g_swpdt.state.secondary_temperature_dc);
    offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                       offset,
                                       SWPDT_UART3_TX_BUFFER_SIZE,
                                       "tSecT",
                                       text_buffer);
  }
  else
  {
    /* 离线时清空副边数据显示，避免残留旧值误导。 */
    offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                       offset,
                                       SWPDT_UART3_TX_BUFFER_SIZE,
                                       "tSecV",
                                       "--");
    offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                       offset,
                                       SWPDT_UART3_TX_BUFFER_SIZE,
                                       "tSecI",
                                       "--");
    offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                       offset,
                                       SWPDT_UART3_TX_BUFFER_SIZE,
                                       "tSecT",
                                       "--");
  }

  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tLink",
                                     (g_swpdt.state.link_online != 0U) ? "ONLINE" : "OFFLINE");
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tRun",
                                     Swpdt_GetRunStateText());
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tTxText",
                                     g_swpdt.state.local_text);
  offset = Swpdt_AppendHmiTextAssign(g_swpdt.uart3_tx_buffer,
                                     offset,
                                     SWPDT_UART3_TX_BUFFER_SIZE,
                                     "tRxText",
                                     g_swpdt.state.remote_text);

  if (offset > 0U)
  {
    g_swpdt.uart3_tx_busy = 1U;
    if (HAL_UART_Transmit_DMA(&huart3, g_swpdt.uart3_tx_buffer, offset) != HAL_OK)
    {
      g_swpdt.uart3_tx_busy = 0U;
    }
  }
}

/* 把当前运行状态按位打包成一个字节。 */
static uint8_t Swpdt_BuildStatusFlags(void)
{
  uint8_t flags = 0U;
  uint8_t debug_mode = g_swpdt.state.debug_mode;

  /* 如果已经收到切换请求但主循环还没真正执行，
   * 这里优先打包“目标调试状态”，便于对端尽早刷新界面。 */
  if (g_swpdt.debug_request_pending != 0U)
  {
    debug_mode = g_swpdt.debug_target_mode;
  }

  if (g_swpdt.state.power_enabled != 0U)
  {
    flags |= SWPDT_CONTROL_FLAG_POWER_ENABLE;
  }
  if (g_swpdt.state.pwm_enabled != 0U)
  {
    flags |= SWPDT_CONTROL_FLAG_PWM_ENABLE;
  }
  if (g_swpdt.state.link_online != 0U)
  {
    flags |= SWPDT_CONTROL_FLAG_LINK_ONLINE;
  }
  if (debug_mode != 0U)
  {
    flags |= SWPDT_CONTROL_FLAG_DEBUG_MODE;
  }
  if (g_swpdt.state.demo_mode != 0U)
  {
    flags |= SWPDT_CONTROL_FLAG_DEMO_MODE;
  }

  return flags;
}

/* 演示模式下生成一组稳定又带轻微波动的模拟值。 */
static void Swpdt_UpdateDemoMeasurements(uint8_t force_update)
{
  uint32_t now = HAL_GetTick();

  if (g_swpdt.state.demo_mode == 0U)
  {
    return;
  }

  if (g_swpdt.state.power_enabled == 0U)
  {
    g_swpdt.state.primary_voltage_mv = 0U;
    g_swpdt.state.primary_current_ma = 0U;
    g_swpdt.state.secondary_voltage_mv = 0U;
    g_swpdt.state.secondary_current_ma = 0U;
    return;
  }

  if ((force_update == 0U) &&
      ((now - g_swpdt.last_demo_update_ms) < SWPDT_DEMO_UPDATE_PERIOD_MS))
  {
    return;
  }

  g_swpdt.last_demo_update_ms = now;
  g_swpdt.state.primary_voltage_mv = Swpdt_GenerateDemoValue(SWPDT_DEMO_PRIMARY_VOLTAGE_MV,
                                                             SWPDT_DEMO_VOLTAGE_JITTER_MV);
  g_swpdt.state.primary_current_ma = Swpdt_GenerateDemoValue(SWPDT_DEMO_PRIMARY_CURRENT_MA,
                                                             SWPDT_DEMO_CURRENT_JITTER_MA);
  g_swpdt.state.primary_temperature_dc = g_swpdt.demo_primary_temperature_dc;
  g_swpdt.state.secondary_voltage_mv = Swpdt_GenerateDemoValue(SWPDT_DEMO_SECONDARY_VOLTAGE_MV,
                                                               SWPDT_DEMO_VOLTAGE_JITTER_MV);
  g_swpdt.state.secondary_current_ma = Swpdt_GenerateDemoValue(SWPDT_DEMO_SECONDARY_CURRENT_MA,
                                                               SWPDT_DEMO_CURRENT_JITTER_MA);
}

/* 通过简易线性同余算法生成演示模式的小幅随机波动。 */
static int32_t Swpdt_GenerateDemoValue(int32_t center_value, int32_t jitter_range)
{
  uint32_t span;
  int32_t offset;

  if (jitter_range <= 0)
  {
    return center_value;
  }

  g_swpdt.demo_prng = g_swpdt.demo_prng * 1664525UL + 1013904223UL;
  span = (uint32_t)(jitter_range * 2L + 1L);
  offset = (int32_t)(g_swpdt.demo_prng % span) - jitter_range;

  return center_value + offset;
}

/* 统一计算串口屏上的运行状态文本，只显示调试/充电/停止状态。 */
static const char *Swpdt_GetRunStateText(void)
{
  if (g_swpdt.state.debug_mode != 0U)
  {
    return "DEBUG";
  }
  if (g_swpdt.state.remote_debug_mode != 0U)
  {
    return "DEBUG";
  }

  return (g_swpdt.state.power_enabled != 0U) ? "CHARGING" : "STOP";
}

/* 向串口屏命令缓冲区追加一条命令，并自动补 0xFF 0xFF 0xFF 结束符。 */
static uint16_t Swpdt_AppendHmiCommand(uint8_t *buffer, uint16_t offset, uint16_t capacity, const char *command)
{
  uint16_t command_length;

  if ((buffer == NULL) || (command == NULL))
  {
    return offset;
  }

  command_length = (uint16_t)strlen(command);
  if ((uint32_t)offset + command_length + 3U > capacity)
  {
    return offset;
  }

  memcpy(&buffer[offset], command, command_length);
  offset = (uint16_t)(offset + command_length);
  buffer[offset++] = 0xFFU;
  buffer[offset++] = 0xFFU;
  buffer[offset++] = 0xFFU;

  return offset;
}

/* 生成形如 tPriV.txt="12.34V" 的串口屏文本赋值命令。 */
static uint16_t Swpdt_AppendHmiTextAssign(uint8_t *buffer,
                                          uint16_t offset,
                                          uint16_t capacity,
                                          const char *component,
                                          const char *value)
{
  char safe_value[SWPDT_TEXT_MAX_LEN];
  char command[96];
  int written;

  if ((component == NULL) || (value == NULL))
  {
    return offset;
  }

  Swpdt_SanitizeForHmi(value, safe_value, sizeof(safe_value));
  written = snprintf(command, sizeof(command), "%s.txt=\"%s\"", component, safe_value);
  if ((written <= 0) || ((uint16_t)written >= sizeof(command)))
  {
    return offset;
  }

  return Swpdt_AppendHmiCommand(buffer, offset, capacity, command);
}

/* 复制一段可打印文本到目标缓冲区。
 * 不可打印字符统一替换成 '?'，避免串口屏和协议显示异常。
 */
static uint8_t Swpdt_CopyPrintableText(char *destination,
                                       uint8_t destination_size,
                                       const uint8_t *source,
                                       uint16_t source_length)
{
  uint8_t out_length = 0U;
  uint16_t index;
  uint8_t current;

  if ((destination == NULL) || (destination_size == 0U))
  {
    return 0U;
  }

  if ((source == NULL) || (source_length == 0U))
  {
    destination[0] = '\0';
    return 0U;
  }

  for (index = 0U; index < source_length; ++index)
  {
    current = source[index];
    if ((current < 0x20U) || (current > 0x7EU))
    {
      /* 非可打印 ASCII 统一替换。 */
      current = '?';
    }

    if (out_length < (destination_size - 1U))
    {
      destination[out_length++] = (char)current;
    }
    else
    {
      break;
    }
  }

  destination[out_length] = '\0';

  if (out_length == 0U)
  {
    memcpy(destination, "--", 3U);
    out_length = 2U;
  }

  return out_length;
}

/* 对即将写入串口屏控件的字符串做安全清洗。
 * 主要过滤双引号、反斜杠和不可打印字符，避免破坏指令格式。
 */
static void Swpdt_SanitizeForHmi(const char *source, char *destination, uint16_t destination_size)
{
  uint16_t index = 0U;
  char current;

  if ((source == NULL) || (destination == NULL) || (destination_size == 0U))
  {
    return;
  }

  while ((source[index] != '\0') && (index < (destination_size - 1U)))
  {
    current = source[index];
    if ((current < 0x20) || (current > 0x7E) || (current == '"') || (current == '\\'))
    {
      destination[index] = ' ';
    }
    else
    {
      destination[index] = current;
    }
    ++index;
  }

  destination[index] = '\0';
}

/* 去掉首尾空格，避免命令匹配受空白字符干扰。 */
static void Swpdt_TrimAscii(char *text)
{
  size_t length;
  size_t start = 0U;
  size_t end;

  if (text == NULL)
  {
    return;
  }

  length = strlen(text);
  if (length == 0U)
  {
    return;
  }

  while ((start < length) && (text[start] == ' '))
  {
    ++start;
  }

  end = length;
  while ((end > start) && (text[end - 1U] == ' '))
  {
    --end;
  }

  if (start > 0U)
  {
    memmove(text, &text[start], end - start);
  }
  text[end - start] = '\0';
}

/* 把毫伏格式化为 x.xxV。 */
static void Swpdt_FormatVoltage(char *buffer, uint16_t buffer_size, int32_t millivolts)
{
  uint32_t absolute_value;

  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return;
  }

  absolute_value = (millivolts >= 0) ? (uint32_t)millivolts : (uint32_t)(-millivolts);
  (void)snprintf(buffer,
                 buffer_size,
                 "%s%lu.%02luV",
                 (millivolts < 0) ? "-" : "",
                 (unsigned long)(absolute_value / 1000U),
                 (unsigned long)((absolute_value % 1000U) / 10U));
}

/* 把毫安格式化为 x.xxxA。 */
static void Swpdt_FormatCurrent(char *buffer, uint16_t buffer_size, int32_t milliamps)
{
  uint32_t absolute_value;

  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return;
  }

  absolute_value = (milliamps >= 0) ? (uint32_t)milliamps : (uint32_t)(-milliamps);
  (void)snprintf(buffer,
                 buffer_size,
                 "%s%lu.%03luA",
                 (milliamps < 0) ? "-" : "",
                 (unsigned long)(absolute_value / 1000U),
                 (unsigned long)(absolute_value % 1000U));
}

/* 把 0.1 摄氏度格式化为 x.xC。 */
static void Swpdt_FormatTemperature(char *buffer, uint16_t buffer_size, int16_t deci_celsius)
{
  uint16_t absolute_value;

  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return;
  }

  absolute_value = (deci_celsius >= 0) ? (uint16_t)deci_celsius : (uint16_t)(-deci_celsius);
  (void)snprintf(buffer,
                 buffer_size,
                 "%s%u.%uC",
                 (deci_celsius < 0) ? "-" : "",
                 (unsigned int)(absolute_value / 10U),
                 (unsigned int)(absolute_value % 10U));
}

/* 判断一帧是否属于周期遥测帧。
 * 遥测会持续重复上报，因此在发送资源紧张时，可以适当让位给控制帧和文本帧。
 */
static uint8_t Swpdt_IsTelemetryFrame(const uint8_t *frame, uint16_t length)
{
  if ((frame == NULL) || (length < 4U))
  {
    return 0U;
  }

  if ((frame[3] == SWPDT_MSG_PRIMARY_TELEMETRY) ||
      (frame[3] == SWPDT_MSG_SECONDARY_TELEMETRY))
  {
    return 1U;
  }

  return 0U;
}

/* USART1 发送仲裁函数。
 * 若串口空闲则立刻发送；
 * 若串口正忙，则先把新帧放入挂起缓冲区，等当前发送完成后补发。
 */
static void Swpdt_QueueOrSendUart1Frame(const uint8_t *frame, uint16_t length)
{
  uint8_t new_is_telemetry;
  uint8_t pending_is_telemetry;

  if ((frame == NULL) || (length == 0U) || (length > SWPDT_UART1_TX_BUFFER_SIZE))
  {
    return;
  }

  /* 调试模式下 PB6 已切到 TIM4_CH1，此时禁止继续使用 USART1。 */
  if (g_swpdt.state.debug_mode != 0U)
  {
    return;
  }

  /* 若此前已有挂起帧未发成功，则优先补发旧帧。 */
  if ((g_swpdt.uart1_tx_busy == 0U) && (g_swpdt.uart1_pending_valid != 0U))
  {
    Swpdt_TrySendQueuedUart1Frame();
  }

  if ((g_swpdt.uart1_tx_busy == 0U) && (g_swpdt.uart1_pending_valid == 0U))
  {
    memcpy(g_swpdt.uart1_tx_buffer, frame, length);
    g_swpdt.uart1_tx_busy = 1U;
    if (HAL_UART_Transmit_DMA(&huart1, g_swpdt.uart1_tx_buffer, length) != HAL_OK)
    {
      /* HAL 若此时内部仍忙，不能直接丢帧，转挂起区等待下一轮重试。 */
      g_swpdt.uart1_tx_busy = 0U;
    }
    else
    {
      return;
    }
  }

  new_is_telemetry = Swpdt_IsTelemetryFrame(frame, length);
  if (g_swpdt.uart1_pending_valid != 0U)
  {
    pending_is_telemetry = Swpdt_IsTelemetryFrame(g_swpdt.uart1_pending_buffer,
                                                  g_swpdt.uart1_pending_length);

    /* 若挂起区里已经是控制帧或文本帧，则不再让新的遥测帧把关键帧覆盖掉。 */
    if ((new_is_telemetry != 0U) && (pending_is_telemetry == 0U))
    {
      return;
    }
  }

  /* 当前仍只保留 1 帧挂起数据，但优先保证关键帧不被遥测覆盖。 */
  memcpy(g_swpdt.uart1_pending_buffer, frame, length);
  g_swpdt.uart1_pending_length = length;
  g_swpdt.uart1_pending_valid = 1U;
}

/* 尝试发送挂起的 USART1 帧。 */
static void Swpdt_TrySendQueuedUart1Frame(void)
{
  if ((g_swpdt.uart1_pending_valid == 0U) ||
      (g_swpdt.uart1_tx_busy != 0U) ||
      (g_swpdt.state.debug_mode != 0U))
  {
    return;
  }

  memcpy(g_swpdt.uart1_tx_buffer, g_swpdt.uart1_pending_buffer, g_swpdt.uart1_pending_length);
  g_swpdt.uart1_tx_busy = 1U;
  if (HAL_UART_Transmit_DMA(&huart1,
                            g_swpdt.uart1_tx_buffer,
                            g_swpdt.uart1_pending_length) != HAL_OK)
  {
    /* 发送启动失败时，保留挂起标志，等待下一拍继续重试。 */
    g_swpdt.uart1_tx_busy = 0U;
  }
  else
  {
    g_swpdt.uart1_pending_valid = 0U;
  }
}

/* 以下 HAL 回调函数是 CubeMX 生成代码与业务层之间的连接点。 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == &hadc1)
  {
    App_OnAdcDmaComplete();
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  App_OnUartRxEvent(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  App_OnUartTxComplete(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  App_OnUartError(huart);
}
