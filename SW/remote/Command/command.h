/**
  ******************************************************************************
  * @file    command.h
  * @brief   单摇杆遥控器 <-> AGV 串口通信协议（V1.1）
  *
  * 帧结构：帧头(2) + 地址(1) + LEN(1) + 功能码(1) + SEQ(1) + 数据域 + CRC16(2)
  *         整帧长度 = LEN + 6，CRC 为 MODBUS CRC16（低字节先发）
  *         协议全文见 Doc/通信协议_单摇杆遥控器_V1.1.md
  *
  * 地址：直接取拨码开关 TW1~TW6 的值（当前 6 位，dip & 0x3F，1~63），全 0 时按 1 处理。
  * 电量：毫伏（uint16），不是百分比。
 * 0x81 控制应答数据域：状态(1 字节) + AGV 工作模式(1 字节)，
 *   模式 1=自动、2=手动、3=定距，0=未知。
  *
  * 上层只需要：
  *   1. 上电调用一次 Command_Init()；
  *   2. 主循环里不断调用 Command_Poll()，内部自己采集输入、管 100ms 节拍、
  *      应答超时、失联判定；
  *   3. 接收由 USART1 的 DMA + 空闲中断完成，回调实现在 command.c 内。
  ******************************************************************************
  */

#ifndef __COMMAND_H__
#define __COMMAND_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ===================== 帧头 ===================== */
#define PROTO_HEAD0               0xA5U
#define PROTO_HEAD1               0x5AU

/* ===================== 功能码 ===================== */
#define PROTO_FC_CTRL             0x01U   /* 上行：控制帧（摇杆+按键+电量） */
#define PROTO_FC_CFG_REPORT       0x02U   /* 上行：配置上报（ADC 原始/滤波值） */
#define PROTO_FC_ENTER_CFG        0x10U   /* 下行：进入配置模式（带上报周期） */
#define PROTO_FC_EXIT_CFG         0x11U   /* 下行：退出配置模式 */
#define PROTO_FC_WRITE_CALIB      0x20U   /* 下行：写标定参数 */
#define PROTO_FC_FACTORY_RESET    0x21U   /* 下行：恢复出厂设置 */
#define PROTO_FC_READ_CALIB       0x30U   /* 下行：读标定参数 */

/* 应答码 = 请求码 | 0x80 */
#define PROTO_FC_ACK_MASK         0x80U

/* ===================== 状态码 ===================== */
#define PROTO_ST_OK               0x00U   /* 成功 */
#define PROTO_ST_UNSUPPORTED      0x01U   /* 功能码不支持 */
#define PROTO_ST_BAD_LENGTH       0x02U   /* 数据长度不对 */
#define PROTO_ST_BAD_PARAM        0x03U   /* 参数越界 */
#define PROTO_ST_BAD_CRC          0x04U   /* CRC 错误（一般不回复） */
#define PROTO_ST_BAD_MODE         0x05U   /* 当前模式不允许 */
#define PROTO_ST_BUSY             0x06U   /* 忙 */
#define PROTO_ST_FLASH_ERR        0x08U   /* Flash 操作失败 */

/* ===================== AGV 工作模式（0x81 第 2 个数据字节） ===================== */
#define PROTO_AGV_MODE_UNKNOWN    0U      /* 未知 / 未收到模式 */
#define PROTO_AGV_MODE_AUTO       1U      /* 自动 */
#define PROTO_AGV_MODE_MANUAL     2U      /* 手动：LED2 常亮 */
#define PROTO_AGV_MODE_FIXED      3U      /* 定距 */

/* ===================== LoRa 定点传输 ===================== */
/* 模块处于定点模式时，每包串口数据前必须加 3 字节：
   目标地址高 + 目标地址低 + 目标信道。
   目标地址取拨码地址（与协议地址一致，0 按 1 处理）。 */
#define LORA_TARGET_CHANNEL       2U      /* 目标信道固定为 2 */
#define LORA_PREFIX_LEN           3U      /* 定点头长度：ADDH + ADDL + CH */

/* ===================== 时序与容量 ===================== */
#define PROTO_CTRL_PERIOD_MS      100U    /* 控制帧周期 */
#define PROTO_ACK_TIMEOUT_MS       50U    /* 应答超时 */
#define PROTO_LOST_CNT             5U     /* 连续失败 5 次判失联(约 500ms) */
#define PROTO_RECOVER_CNT          3U     /* 连续成功 3 次判恢复 */

#define PROTO_CFG_PERIOD_DEF_MS    100U   /* 配置上报默认周期 */
#define PROTO_CFG_PERIOD_MIN_MS    20U    /* 0x10 参数下限(2 -> 20ms) */
#define PROTO_CFG_PERIOD_MAX_MS    500U   /* 0x10 参数上限(50 -> 500ms) */
#define PROTO_CFG_TIMEOUT_MS       60000U /* 配置模式 60s 无下行帧自动退出 */

#define PROTO_RX_GAP_MS            50U    /* 帧内字节间隔超时，超时复位解析器 */
#define PROTO_RX_CHUNK             64U    /* 单次 DMA 接收缓冲长度 */
#define PROTO_FIFO_SIZE            256U   /* 接收 FIFO（必须是 2 的幂） */
#define PROTO_FRAME_MAX            40U    /* 最长帧 38B，缓冲区留余量 */
#define PROTO_MAX_LEN              32U    /* LEN 字段合法上限 */

/* ===================== LED 指示参数 ===================== */
/* LED3 = 通信指示：链路正常(能收到本机地址的合法帧)时闪烁，失联/从未收到时熄灭 */
#define PROTO_COMM_BLINK_MS       500U    /* 通信正常时 LED3 的闪烁周期(ms) */

/* ===================== 调试开关 ===================== */
/* 1: 打开 500ms 的 ASCII 调试打印；0: 关闭。
   注意：USART1 现在跑二进制协议帧，ASCII 打印会和协议帧混在一条线上，
   接 AGV 联调时必须为 0，只有纯串口助手调试时才改成 1。 */
#define DEBUG_PRINT_EN            0U

/* ===================== 输入数据 ===================== */
typedef struct {
	int16_t  joyX;        /* 已标定 X，-1000~+1000（0.1%） */
	int16_t  joyY;        /* 已标定 Y */
	uint16_t vbatMv;      /* 电池电压，毫伏 */
	uint8_t  key;         /* 按键位图 bit0~3=SW1~SW4，bit4=摇杆按键 */
	uint8_t  dip;         /* 拨码开关值 0~63（当前 6 位拨码） */
	uint16_t rawX;        /* 摇杆 X 原始 ADC 值 */
	uint16_t rawY;        /* 摇杆 Y 原始 ADC 值 */
	int16_t  filtX;       /* 摇杆 X 滤波后的 ADC 值 */
	int16_t  filtY;       /* 摇杆 Y 滤波后的 ADC 值 */
} command_input_t;

/* ===================== 运行统计（调试用） ===================== */
typedef struct {
	uint32_t txCnt;       /* 上行帧总数 */
	uint32_t ackOkCnt;    /* 收到有效应答次数 */
	uint32_t ackFailCnt;  /* 应答超时次数 */
	uint32_t crcErrCnt;   /* CRC 错误帧数 */
	uint32_t lenErrCnt;   /* 长度错误帧数 */
	uint32_t addrErrCnt;  /* 地址不匹配帧数 */
	uint32_t echoCnt;     /* 自回显滤除帧数 */
	uint32_t overflowCnt; /* 接收 FIFO 溢出字节数 */
	uint32_t rxErrCnt;    /* 串口错误次数 */
} command_stats_t;

/* ===================== 对外接口 ===================== */
/* 上电初始化：清状态、启动 USART1 的 DMA + 空闲中断接收 */
void Command_Init(void);

/* 主循环调用（越勤越好）：内部采集 ADC/按键/拨码并自计时收发 */
void Command_Poll(void);

/* 当前是否处于配置模式（标定模式） */
bool Command_IsConfigMode(void);

/* 当前地址（6 位拨码值 & 0x3F，全 0 时返回 1） */
uint8_t Command_GetAddress(void);

/* 最近一次 0x81 应答中的 AGV 工作模式（PROTO_AGV_MODE_xxx，未知返回 0） */
uint8_t Command_GetAgvMode(void);

/* 取统计信息 */
const command_stats_t *Command_GetStats(void);

/* ========== 串口借用（给 LoRa 模块的 AT 配置用，只由 lora.c 调用） ========== */
/* 关掉 USART1 的 DMA 接收并把解析器复位，串口交给调用者独占 */
void Command_LoraLock(void);

/* 归还串口：重新挂 DMA 接收，下一帧控制帧从此刻重新计时 */
void Command_LoraUnlock(void);

#endif /* __COMMAND_H__ */
