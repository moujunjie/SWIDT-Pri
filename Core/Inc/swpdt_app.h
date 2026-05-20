#ifndef __SWPDT_APP_H__
#define __SWPDT_APP_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "swpdt_config.h"

/* 应用层核心状态。
 * 这里保存原边本地测量值、副边上传值、文本交互内容以及运行状态。
 */
typedef struct
{
  /* 原边实时测量值，单位分别为 mV、mA、0.1 摄氏度。 */
  int32_t primary_voltage_mv;
  int32_t primary_current_ma;
  int16_t primary_temperature_dc;

  /* 副边通过 USART1 协议上传的实时测量值。 */
  int32_t secondary_voltage_mv;
  int32_t secondary_current_ma;
  int16_t secondary_temperature_dc;

  /* 本地串口屏键盘输入的文本。 */
  char local_text[SWPDT_TEXT_MAX_LEN];
  /* 从副边接收到并显示的文本。 */
  char remote_text[SWPDT_TEXT_MAX_LEN];

  /* 功率桥使能状态。 */
  uint8_t power_enabled;
  /* PWM 输出状态。 */
  uint8_t pwm_enabled;
  /* 原副边链路在线状态。 */
  uint8_t link_online;
  /* 调试模式状态。1 表示 PB6 输出 20kHz PWM，0 表示 PB6 作为 USART1_TX。 */
  uint8_t debug_mode;
  /* 对端调试模式状态。用于界面显示对端是否已进入调试模式。 */
  uint8_t remote_debug_mode;
  /* 演示模式状态。1 表示本端正在使用模拟电压/电流数据做演示。 */
  uint8_t demo_mode;
  /* 对端演示模式状态。用于界面显示对端是否已进入演示模式。 */
  uint8_t remote_demo_mode;
} swpdt_app_state_t;

/* 初始化应用层：启动 ADC、串口接收、PWM 状态和串口屏开机界面。 */
void App_Init(void);
/* 应用层主循环：处理采样、发遥测、刷串口屏。 */
void App_Run(void);
/* ADC DMA 完成事件桥接。 */
void App_OnAdcDmaComplete(void);
/* UART 空闲接收事件桥接。 */
void App_OnUartRxEvent(UART_HandleTypeDef *huart, uint16_t size);
/* UART DMA 发送完成事件桥接。 */
void App_OnUartTxComplete(UART_HandleTypeDef *huart);
/* UART 错误事件桥接。 */
void App_OnUartError(UART_HandleTypeDef *huart);
/* 获取当前应用层状态。 */
const swpdt_app_state_t *App_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* __SWPDT_APP_H__ */
