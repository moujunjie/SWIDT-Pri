#include "swpdt_protocol.h"

#include <string.h>

/* 丢弃解析缓冲区前面的若干字节。
 * 当发现帧头错误、版本错误或 CRC 错误时，用这个函数把无效数据滑过去，
 * 以便继续在后续字节中寻找新的合法帧头。
 */
static void SwpdtParser_DiscardBytes(swpdt_parser_t *parser, uint16_t count)
{
  if ((parser == NULL) || (count == 0U) || (count > parser->used))
  {
    return;
  }

  if (count < parser->used)
  {
    memmove(parser->buffer, &parser->buffer[count], (size_t)(parser->used - count));
  }
  parser->used = (uint16_t)(parser->used - count);
}

/* 解析器初始化，清空缓存和已用长度。 */
void SwpdtParser_Init(swpdt_parser_t *parser)
{
  if (parser == NULL)
  {
    return;
  }

  memset(parser, 0, sizeof(*parser));
}

/* CRC16 计算函数。
 * 使用多项式 0xA001、初值 0xFFFF，适合当前串口通信场景。
 */
uint16_t SwpdtProtocol_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint16_t index;
  uint8_t bit;

  for (index = 0U; index < length; ++index)
  {
    crc ^= data[index];
    for (bit = 0U; bit < 8U; ++bit)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
      }
      else
      {
        crc >>= 1U;
      }
    }
  }

  return crc;
}

/* 根据协议格式组装一帧完整数据。 */
uint16_t SwpdtProtocol_BuildFrame(uint8_t type,
                                  uint8_t sequence,
                                  const uint8_t *payload,
                                  uint8_t payload_length,
                                  uint8_t *out_buffer,
                                  uint16_t out_buffer_size)
{
  uint16_t frame_length;
  uint16_t crc;

  if ((out_buffer == NULL) || (payload_length > SWPDT_MAX_PAYLOAD_LEN))
  {
    return 0U;
  }

  frame_length = (uint16_t)(SWPDT_FRAME_OVERHEAD + payload_length);
  if (frame_length > out_buffer_size)
  {
    return 0U;
  }

  out_buffer[0] = SWPDT_FRAME_SYNC_0;
  out_buffer[1] = SWPDT_FRAME_SYNC_1;
  out_buffer[2] = SWPDT_FRAME_VERSION;
  out_buffer[3] = type;
  out_buffer[4] = sequence;
  out_buffer[5] = payload_length;

  if ((payload_length > 0U) && (payload != NULL))
  {
    memcpy(&out_buffer[6], payload, payload_length);
  }

  crc = SwpdtProtocol_Crc16(&out_buffer[2], (uint16_t)(4U + payload_length));
  SwpdtProtocol_WriteU16LE(&out_buffer[6U + payload_length], crc);

  return frame_length;
}

/* 向解析器推入新接收的数据，并尝试解析出一帧。
 * 这里同时兼容三种情况：
 * 1. 半包：当前数据不够一帧，先缓存等待下次继续。
 * 2. 粘包：一次收到了多帧，调用者可以循环取出。
 * 3. 脏数据：通过帧头查找和 CRC 自动恢复同步。
 */
bool SwpdtParser_Push(swpdt_parser_t *parser,
                      const uint8_t *data,
                      uint16_t length,
                      swpdt_frame_t *frame)
{
  uint16_t frame_length;
  uint16_t expected_crc;
  uint16_t actual_crc;
  uint16_t copy_length;
  uint16_t index;

  if ((parser == NULL) || (frame == NULL))
  {
    return false;
  }

  if ((data != NULL) && (length > 0U))
  {
    /* 如果新数据会把缓冲区撑满，则直接清空旧数据重新同步。 */
    if ((uint32_t)parser->used + length > SWPDT_PARSER_BUFFER_LEN)
    {
      parser->used = 0U;
    }

    /* 只拷贝还能容纳的部分，防止越界。 */
    copy_length = length;
    if ((uint32_t)copy_length > (uint32_t)(SWPDT_PARSER_BUFFER_LEN - parser->used))
    {
      copy_length = (uint16_t)(SWPDT_PARSER_BUFFER_LEN - parser->used);
    }

    memcpy(&parser->buffer[parser->used], data, copy_length);
    parser->used = (uint16_t)(parser->used + copy_length);
  }

  while (parser->used >= SWPDT_FRAME_OVERHEAD)
  {
    /* 先找帧头。如果当前位置不是帧头，就向后滑动查找下一个同步点。 */
    if ((parser->buffer[0] != SWPDT_FRAME_SYNC_0) || (parser->buffer[1] != SWPDT_FRAME_SYNC_1))
    {
      for (index = 1U; index < parser->used; ++index)
      {
        if ((parser->buffer[index] == SWPDT_FRAME_SYNC_0) &&
            ((index + 1U) < parser->used) &&
            (parser->buffer[index + 1U] == SWPDT_FRAME_SYNC_1))
        {
          break;
        }
      }

      if (index >= parser->used)
      {
        parser->used = 0U;
      }
      else
      {
        SwpdtParser_DiscardBytes(parser, index);
      }
      continue;
    }

    /* 协议版本不对时，说明当前同步位置不可靠，丢掉帧头重新找。 */
    if (parser->buffer[2] != SWPDT_FRAME_VERSION)
    {
      SwpdtParser_DiscardBytes(parser, 2U);
      continue;
    }

    /* 负载长度超限时认为该帧无效。 */
    if (parser->buffer[5] > SWPDT_MAX_PAYLOAD_LEN)
    {
      SwpdtParser_DiscardBytes(parser, 2U);
      continue;
    }

    /* 数据还不够组成完整帧时，先返回等待下次接收。 */
    frame_length = (uint16_t)(SWPDT_FRAME_OVERHEAD + parser->buffer[5]);
    if (parser->used < frame_length)
    {
      return false;
    }

    /* 收满一帧后再做 CRC 校验。 */
    expected_crc = SwpdtProtocol_ReadU16LE(&parser->buffer[6U + parser->buffer[5]]);
    actual_crc = SwpdtProtocol_Crc16(&parser->buffer[2], (uint16_t)(4U + parser->buffer[5]));
    if (expected_crc != actual_crc)
    {
      /* CRC 错误只丢 1 个字节，尽量保留后面可能正确的帧头。 */
      SwpdtParser_DiscardBytes(parser, 1U);
      continue;
    }

    /* 解析成功后，把内容拷贝给上层。 */
    frame->type = parser->buffer[3];
    frame->sequence = parser->buffer[4];
    frame->payload_length = parser->buffer[5];
    if (frame->payload_length > 0U)
    {
      memcpy(frame->payload, &parser->buffer[6], frame->payload_length);
    }

    SwpdtParser_DiscardBytes(parser, frame_length);
    return true;
  }

  return false;
}

/* 以小端格式写入无符号 16 位整数。 */
void SwpdtProtocol_WriteU16LE(uint8_t *buffer, uint16_t value)
{
  if (buffer == NULL)
  {
    return;
  }

  buffer[0] = (uint8_t)(value & 0xFFU);
  buffer[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

/* 以小端格式写入有符号 16 位整数。 */
void SwpdtProtocol_WriteI16LE(uint8_t *buffer, int16_t value)
{
  SwpdtProtocol_WriteU16LE(buffer, (uint16_t)value);
}

/* 以小端格式写入有符号 32 位整数。 */
void SwpdtProtocol_WriteI32LE(uint8_t *buffer, int32_t value)
{
  uint32_t raw_value = (uint32_t)value;

  if (buffer == NULL)
  {
    return;
  }

  buffer[0] = (uint8_t)(raw_value & 0xFFU);
  buffer[1] = (uint8_t)((raw_value >> 8U) & 0xFFU);
  buffer[2] = (uint8_t)((raw_value >> 16U) & 0xFFU);
  buffer[3] = (uint8_t)((raw_value >> 24U) & 0xFFU);
}

/* 从小端字节流中读取无符号 16 位整数。 */
uint16_t SwpdtProtocol_ReadU16LE(const uint8_t *buffer)
{
  if (buffer == NULL)
  {
    return 0U;
  }

  return (uint16_t)((uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8U));
}

/* 从小端字节流中读取有符号 16 位整数。 */
int16_t SwpdtProtocol_ReadI16LE(const uint8_t *buffer)
{
  return (int16_t)SwpdtProtocol_ReadU16LE(buffer);
}

/* 从小端字节流中读取有符号 32 位整数。 */
int32_t SwpdtProtocol_ReadI32LE(const uint8_t *buffer)
{
  uint32_t value;

  if (buffer == NULL)
  {
    return 0;
  }

  value = (uint32_t)buffer[0]
        | ((uint32_t)buffer[1] << 8U)
        | ((uint32_t)buffer[2] << 16U)
        | ((uint32_t)buffer[3] << 24U);

  return (int32_t)value;
}
