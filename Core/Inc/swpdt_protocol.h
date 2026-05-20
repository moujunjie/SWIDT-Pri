#ifndef __SWPDT_PROTOCOL_H__
#define __SWPDT_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

/* 自定义串口协议格式：
 * Byte0~1   帧头 0x55 0xAA
 * Byte2     协议版本
 * Byte3     消息类型
 * Byte4     序号
 * Byte5     负载长度
 * Byte6...  负载数据
 * 最后2字节 CRC16（小端）
 */
#define SWPDT_FRAME_SYNC_0                  0x55U
#define SWPDT_FRAME_SYNC_1                  0xAAU
#define SWPDT_FRAME_VERSION                 0x01U
#define SWPDT_FRAME_OVERHEAD                8U
#define SWPDT_MAX_PAYLOAD_LEN              96U
#define SWPDT_MAX_FRAME_LEN                (SWPDT_MAX_PAYLOAD_LEN + SWPDT_FRAME_OVERHEAD)
#define SWPDT_PARSER_BUFFER_LEN            (SWPDT_MAX_FRAME_LEN * 2U)

/* 协议消息类型定义。 */
typedef enum
{
  /* 原边发送给副边的遥测数据。 */
  SWPDT_MSG_PRIMARY_TELEMETRY   = 0x10U,
  /* 副边发送给原边的遥测数据。 */
  SWPDT_MSG_SECONDARY_TELEMETRY = 0x11U,
  /* 键盘输入等文本消息。 */
  SWPDT_MSG_TEXT                = 0x20U,
  /* 启停等控制状态同步消息。 */
  SWPDT_MSG_CONTROL             = 0x30U,
  /* 预留的确认应答消息。 */
  SWPDT_MSG_ACK                 = 0xF0U
} swpdt_message_type_t;

/* 控制标志位。一个字节中可按位组合多个状态。 */
typedef enum
{
  SWPDT_CONTROL_FLAG_POWER_ENABLE = 0x01U,
  SWPDT_CONTROL_FLAG_PWM_ENABLE   = 0x02U,
  SWPDT_CONTROL_FLAG_LINK_ONLINE  = 0x04U,
  /* 调试模式下，PB6 不再作为 USART1_TX，而是输出 20kHz 调试 PWM。 */
  SWPDT_CONTROL_FLAG_DEBUG_MODE   = 0x08U,
  /* 演示模式下，双方显示和上传的是模拟数据，不进行真实能量传输。 */
  SWPDT_CONTROL_FLAG_DEMO_MODE    = 0x10U
} swpdt_control_flag_t;

/* 解析完成后交给应用层的标准协议帧。 */
typedef struct
{
  /* 消息类型。 */
  uint8_t type;
  /* 帧序号。 */
  uint8_t sequence;
  /* 负载有效长度。 */
  uint8_t payload_length;
  /* 负载数据区。 */
  uint8_t payload[SWPDT_MAX_PAYLOAD_LEN];
} swpdt_frame_t;

/* 协议解析器上下文。
 * USART1 使用 DMA + 空闲中断接收，不同帧可能发生粘包或半包，
 * 因此需要这个缓冲区持续积累并解析数据。
 */
typedef struct
{
  uint8_t buffer[SWPDT_PARSER_BUFFER_LEN];
  uint16_t used;
} swpdt_parser_t;

/* 初始化解析器。 */
void SwpdtParser_Init(swpdt_parser_t *parser);
/* 推入新接收的数据，并尝试解析出 1 帧。
 * 若返回 true，调用者可以继续传入 data=NULL、length=0 取出剩余帧。
 */
bool SwpdtParser_Push(swpdt_parser_t *parser,
                      const uint8_t *data,
                      uint16_t length,
                      swpdt_frame_t *frame);

/* 按协议格式组帧。 */
uint16_t SwpdtProtocol_BuildFrame(uint8_t type,
                                  uint8_t sequence,
                                  const uint8_t *payload,
                                  uint8_t payload_length,
                                  uint8_t *out_buffer,
                                  uint16_t out_buffer_size);

/* CRC16 计算函数。 */
uint16_t SwpdtProtocol_Crc16(const uint8_t *data, uint16_t length);

/* 小端读写工具函数，保证协议负载字节序一致。 */
void SwpdtProtocol_WriteU16LE(uint8_t *buffer, uint16_t value);
void SwpdtProtocol_WriteI16LE(uint8_t *buffer, int16_t value);
void SwpdtProtocol_WriteI32LE(uint8_t *buffer, int32_t value);
uint16_t SwpdtProtocol_ReadU16LE(const uint8_t *buffer);
int16_t SwpdtProtocol_ReadI16LE(const uint8_t *buffer);
int32_t SwpdtProtocol_ReadI32LE(const uint8_t *buffer);

#ifdef __cplusplus
}
#endif

#endif /* __SWPDT_PROTOCOL_H__ */
