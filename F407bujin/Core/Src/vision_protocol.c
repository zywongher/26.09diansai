/* Includes ------------------------------------------------------------------*/
#include "vision_protocol.h"
#include "usart.h"
#include "dma.h"
#include <string.h>
#include <stdio.h>

/* ============================================================
 * 全局变量
 * ============================================================ */
__IO bool     vision_frame_ready = false;
__IO VisionFrame_t vision_frame;
__IO uint8_t  vision_rx_buf[VISION_BUF_LEN] = {0};
__IO uint16_t vision_rx_len = 0;

/* ============================================================
 * 解析状态机变量
 * ============================================================ */
static VisionParserState_t parser_state = VSTATE_SYNC1;
static uint16_t parser_idx = 0;
static uint8_t  parser_type = 0;
static uint8_t  parser_length = 0;
static uint8_t  parser_buf[VISION_BUF_LEN] = {0};

/* ============================================================
 * 内部辅助函数
 * ============================================================ */

/**
  * @brief  计算 XOR8 校验值
  */
static uint8_t Vision_CalcChecksum(const uint8_t *data, uint16_t len)
{
    uint8_t cs = 0;
    for (uint16_t i = 0; i < len; i++) {
        cs ^= data[i];
    }
    return cs;
}

/**
  * @brief  从字节流解析 int16 (大端序)
  */
static int16_t ReadInt16BE(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/**
  * @brief  从字节流解析 uint16 (大端序)
  */
static uint16_t ReadUint16BE(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | p[1];
}

/**
  * @brief  解析基本目标 (8 字节)
  */
static void ParseBasicTarget(const uint8_t *p, VisionTarget_Basic_t *t)
{
    t->cx     = ReadInt16BE(p + 0);
    t->cy     = ReadInt16BE(p + 2);
    t->width  = ReadUint16BE(p + 4);
    t->height = ReadUint16BE(p + 6);
}

/**
  * @brief  解析扩展目标 (12 字节)
  */
static void ParseExtTarget(const uint8_t *p, VisionTarget_Ext_t *t)
{
    t->cx         = ReadInt16BE(p + 0);
    t->cy         = ReadInt16BE(p + 2);
    t->width      = ReadUint16BE(p + 4);
    t->height     = ReadUint16BE(p + 6);
    t->angle      = ReadInt16BE(p + 8);
    t->class_id   = p[10];
    t->confidence = p[11];
}

/* ============================================================
 * 状态机解析器
 * ============================================================ */

/**
  * @brief  逐字节喂入解析状态机
  * @param  data: 数据流
  * @param  len:  数据长度
  * @param  out:  解析输出
  * @retval true=解析出一帧, false=尚未完成
  */
bool Vision_Parse(const uint8_t *data, uint16_t len, VisionFrame_t *out)
{
    for (uint16_t i = 0; i < len; i++)
    {
        uint8_t byte = data[i];

        switch (parser_state)
        {
            /* ---- 同步帧头1 ---- */
            case VSTATE_SYNC1:
                if (byte == VISION_FRAME_SOF1) {
                    parser_buf[0] = byte;
                    parser_state = VSTATE_SYNC2;
                }
                break;

            /* ---- 同步帧头2 ---- */
            case VSTATE_SYNC2:
                if (byte == VISION_FRAME_SOF2) {
                    parser_buf[1] = byte;
                    parser_state = VSTATE_TYPE;
                } else if (byte != VISION_FRAME_SOF1) {
                    /* 非法字节, 回到初始态 */
                    parser_state = VSTATE_SYNC1;
                }
                /* 如果是 SOF1, 保持在 SYNC2 (相当于重新开始等待 SOF2) */
                break;

            /* ---- 读取类型 ---- */
            case VSTATE_TYPE:
                parser_type = byte;
                parser_buf[2] = byte;
                parser_state = VSTATE_LENGTH;
                break;

            /* ---- 读取长度 ---- */
            case VSTATE_LENGTH:
                parser_length = byte;
                if (parser_length > VISION_BUF_LEN - 5) {
                    /* 长度非法, 重新同步 */
                    parser_state = VSTATE_SYNC1;
                } else {
                    parser_buf[3] = byte;
                    parser_idx = 4;
                    parser_state = (parser_length > 0)
                                 ? VSTATE_PAYLOAD
                                 : VSTATE_CHECKSUM;
                }
                break;

            /* ---- 读取 Payload ---- */
            case VSTATE_PAYLOAD:
                parser_buf[parser_idx++] = byte;
                if ((parser_idx - 4) >= parser_length) {
                    parser_state = VSTATE_CHECKSUM;
                }
                break;

            /* ---- 校验 ---- */
            case VSTATE_CHECKSUM:
            {
                uint8_t calc_cs = Vision_CalcChecksum(parser_buf, parser_idx);
                if (byte == calc_cs)
                {
                    /* 校验通过, 填充输出 */
                    memset(out, 0, sizeof(VisionFrame_t));

                    switch (parser_type)
                    {
                        case VISION_TYPE_BASIC:
                            if (parser_length >= 8) {
                                out->type = VISION_BASIC;
                                ParseBasicTarget(&parser_buf[4], &out->data.basic);
                            }
                            break;

                        case VISION_TYPE_EXTENDED:
                            if (parser_length >= 12) {
                                out->type = VISION_EXT;
                                ParseExtTarget(&parser_buf[4], &out->data.extended);
                            }
                            break;

                        case VISION_TYPE_MULTI:
                            if (parser_length >= 1) {
                                uint8_t count = parser_buf[4];
                                if (count > VISION_MAX_TARGETS)
                                    count = VISION_MAX_TARGETS;
                                out->type = VISION_MULTI;
                                out->data.multi.count = count;
                                for (uint8_t t = 0; t < count; t++) {
                                    ParseBasicTarget(
                                        &parser_buf[5 + t * 8],
                                        &out->data.multi.targets[t]);
                                }
                            }
                            break;

                        case VISION_TYPE_DEBUG_TEXT:
                            out->type = VISION_DEBUG;
                            uint16_t copy_len = parser_length < (VISION_BUF_LEN - 5)
                                              ? parser_length
                                              : (VISION_BUF_LEN - 6);
                            memcpy(out->data.debug_text, &parser_buf[4], copy_len);
                            out->data.debug_text[copy_len] = '\0';
                            break;

                        default:
                            /* 未知类型, 丢弃 */
                            break;
                    }

                    parser_state = VSTATE_SYNC1;
                    return true;  /* 成功解析一帧 */
                }
                /* 校验失败, 重新同步 */
                parser_state = VSTATE_SYNC1;
                break;
            }
        }
    }
    return false;  /* 数据不足, 继续等待 */
}

/* ============================================================
 * 公开 API
 * ============================================================ */

/**
  * @brief  初始化 UART4 视觉接收
  * @note   使能 IDLE 中断 + 启动 DMA 接收, 复用 USART2 的成熟方案
  */
void Vision_UART_Init(void)
{
    /* 清除 IDLE 标志 */
    __HAL_UART_CLEAR_IDLEFLAG(&huart4);

    /* 使能 UART4 IDLE 中断 */
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE);

    /* 启动 DMA 循环接收 (即使 DMA 配置为 NORMAL, 每次 IDLE 后重新启动即可) */
    HAL_UART_Receive_DMA(&huart4, (uint8_t *)vision_rx_buf, VISION_BUF_LEN);

    /* 重置解析器 */
    Vision_ResetParser();
}

/**
  * @brief  UART4 IDLE 中断回调: 将收到的数据喂入解析器
  * @param  len: 本次 DMA 收到的字节数
  */
void Vision_OnRxIdle(uint16_t len)
{
    if (len == 0) return;

    VisionFrame_t tmp;
    if (Vision_Parse((uint8_t *)vision_rx_buf, len, &tmp))
    {
        /* 解析成功, 存入共享帧, 置位标志 */
        vision_frame = tmp;
        vision_frame_ready = true;
    }
}

/**
  * @brief  获取最新帧 (非阻塞, 读后自动清除)
  */
bool Vision_GetFrame(VisionFrame_t *out)
{
    if (vision_frame_ready && out) {
        *out = vision_frame;
        vision_frame_ready = false;
        return true;
    }
    return false;
}

/**
  * @brief  重置解析状态机
  */
void Vision_ResetParser(void)
{
    parser_state = VSTATE_SYNC1;
    parser_idx   = 0;
    parser_type  = 0;
    parser_length = 0;
    vision_frame_ready = false;
    memset((void *)&vision_frame, 0, sizeof(vision_frame));
}

/**
  * @brief  将解析结果格式化为可读字符串 (方便用 UART_SendStr 输出)
  */
int Vision_TargetToString(const VisionFrame_t *f, char *buf, int maxlen)
{
    if (!f || !buf) return 0;

    switch (f->type)
    {
        case VISION_BASIC:
            return snprintf(buf, maxlen,
                "Basic: cx=%d cy=%d w=%u h=%u",
                f->data.basic.cx, f->data.basic.cy,
                f->data.basic.width, f->data.basic.height);

        case VISION_EXT:
            return snprintf(buf, maxlen,
                "Ext: cx=%d cy=%d w=%u h=%u angle=%d.%d cls=%u conf=%u%%",
                f->data.extended.cx, f->data.extended.cy,
                f->data.extended.width, f->data.extended.height,
                f->data.extended.angle / 10, abs(f->data.extended.angle) % 10,
                f->data.extended.class_id, f->data.extended.confidence);

        case VISION_MULTI:
        {
            int pos = snprintf(buf, maxlen, "Multi[%u]:", f->data.multi.count);
            for (uint8_t i = 0; i < f->data.multi.count && pos < maxlen - 1; i++) {
                pos += snprintf(buf + pos, maxlen - pos,
                    " T%d(%d,%d,%u,%u)",
                    i,
                    f->data.multi.targets[i].cx,
                    f->data.multi.targets[i].cy,
                    f->data.multi.targets[i].width,
                    f->data.multi.targets[i].height);
            }
            return pos;
        }

        case VISION_DEBUG:
            return snprintf(buf, maxlen, "Debug: %s", f->data.debug_text);

        case VISION_NONE:
        default:
            return snprintf(buf, maxlen, "No frame");
    }
}
