#ifndef __VISION_PROTOCOL_H
#define __VISION_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>

/* ============================================================
 * 协议常量
 * ============================================================ */
#define VISION_FRAME_SOF1       0xAA    /* 帧头1 */
#define VISION_FRAME_SOF2       0x55    /* 帧头2 */

#define VISION_TYPE_BASIC       0x01    /* 单目标-基本 */
#define VISION_TYPE_EXTENDED    0x02    /* 单目标-扩展 */
#define VISION_TYPE_MULTI       0x03    /* 多目标 */
#define VISION_TYPE_DEBUG_TEXT  0xFE    /* 调试文本 */

#define VISION_MAX_TARGETS      8       /* 多目标帧最大目标数 */
#define VISION_BUF_LEN          256     /* 接收缓冲区大小 */

/* ============================================================
 * 数据结构
 * ============================================================ */

/* 基本目标信息 */
typedef struct {
    int16_t  cx;        /* 中心 X 坐标 (像素) */
    int16_t  cy;        /* 中心 Y 坐标 (像素) */
    uint16_t width;     /* 宽度 (像素) */
    uint16_t height;    /* 高度 (像素) */
} VisionTarget_Basic_t;

/* 扩展目标信息 */
typedef struct {
    int16_t  cx;        /* 中心 X 坐标 (像素) */
    int16_t  cy;        /* 中心 Y 坐标 (像素) */
    uint16_t width;     /* 宽度 (像素) */
    uint16_t height;    /* 高度 (像素) */
    int16_t  angle;     /* 角度 (degree×10, e.g. 450 = 45.0°) */
    uint8_t  class_id;  /* 类别 ID */
    uint8_t  confidence; /* 置信度 (0~100) */
} VisionTarget_Ext_t;

/* 帧类型枚举 */
typedef enum {
    VISION_NONE    = 0x00,  /* 无有效帧 */
    VISION_BASIC   = 0x01,  /* 单目标基本帧 */
    VISION_EXT     = 0x02,  /* 单目标扩展帧 */
    VISION_MULTI   = 0x03,  /* 多目标帧 */
    VISION_DEBUG   = 0xFE,  /* 调试文本帧 */
} VisionFrameType_t;

/* 解析结果 */
typedef struct {
    VisionFrameType_t type;                     /* 帧类型 */
    union {
        VisionTarget_Basic_t basic;             /* 单目标-基本 */
        VisionTarget_Ext_t   extended;          /* 单目标-扩展 */
        struct {
            uint8_t           count;                              /* 目标数量 */
            VisionTarget_Basic_t targets[VISION_MAX_TARGETS];     /* 目标列表 */
        } multi;
        char debug_text[VISION_BUF_LEN - 4];    /* 调试文本 */
    } data;
} VisionFrame_t;

/* 帧解析状态机 */
typedef enum {
    VSTATE_SYNC1,       /* 等待 SOF1 */
    VSTATE_SYNC2,       /* 等待 SOF2 */
    VSTATE_TYPE,        /* 读取类型 */
    VSTATE_LENGTH,      /* 读取长度 */
    VSTATE_PAYLOAD,     /* 读取数据 */
    VSTATE_CHECKSUM,    /* 校验 */
} VisionParserState_t;

/* ============================================================
 * 外部变量声明
 * ============================================================ */
extern __IO bool     vision_frame_ready;                    /* 一帧解析完成标志 */
extern __IO VisionFrame_t vision_frame;                     /* 解析结果 */
extern __IO uint8_t  vision_rx_buf[VISION_BUF_LEN];        /* DMA 接收缓冲区 */
extern __IO uint16_t vision_rx_len;                         /* 本次接收字节数 */

/* ============================================================
 * API 函数声明
 * ============================================================ */

/* 初始化 UART4 视觉接收 (DMA + IDLE 中断) */
void Vision_UART_Init(void);

/* 在 UART4 IDLE 中断中调用, 将 DMA 数据送入解析器 */
void Vision_OnRxIdle(uint16_t len);

/* 手动解析一帧 (由 Vision_OnRxIdle 内部调用, 也可单独使用) */
bool Vision_Parse(const uint8_t *data, uint16_t len, VisionFrame_t *out);

/* 获取目标信息的可读字符串 (用于调试输出) */
int Vision_TargetToString(const VisionFrame_t *f, char *buf, int maxlen);

/* 重置解析状态机 */
void Vision_ResetParser(void);

/* 返回最新解析出的一帧 (非阻塞, 读取后自动清除标志) */
bool Vision_GetFrame(VisionFrame_t *out);

#endif /* __VISION_PROTOCOL_H_ */
