/**
  ******************************************************************************
  * @file    lora.h
  * @brief   E290-400R20D LoRa 模块地址（ID）自动同步
  *
  * 需求：上电时按拨码值（当前硬件 6 位，TW1~TW6；TW7 后续从 PCB 去掉）
  *       设置模块地址，拨码变化时立即切换。
  *       只改模块地址（ADDH=0x00, ADDL=ID），其它参数（信道/网络ID/空速/密钥/
  *       串口波特率/发射功率）一律不动。
  *
  * 手册要点（Doc/E290-xxxRxxx_UserManual_CN_V1.3.pdf）：
  *   - 地址寄存器：0x00 = ADDH，0x01 = ADDL，出厂 0x0000，0xFFFF 为广播/监听地址；
  *   - 改寄存器必须先进配置模式（模式 2，AT+MODE=2），且**配置模式只支持 9600-8N1**；
  *   - 传输模式（模式 0）下也能直接发 AT+MODE=2 切模式，切完模块串口变 9600；
  *   - 模块参数掉电保存，地址已一致时不必重复写（模块内部 Flash 有擦写寿命）。
  *
  * 用法：
  *   1. main 里 Command_Init() 之后调用一次 Lora_Init()（按拨码同步一次地址）；
  *   2. 拨码变化由 key.c 的 OnDipChanged() 调 Lora_SetId()，不需要额外轮询。
  ******************************************************************************
  */

#ifndef __LORA_H__
#define __LORA_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* 拨码全 0 时使用的 ID，与协议里的"地址 0 按 1 处理"保持一致；
   如果确实需要 ID=0，把这里改成 0U 即可（协议地址规则仍是 0→1，两者独立）。 */
#define LORA_ID_MIN     1U
#define LORA_ID_MAX     127U    /* 模块地址上限；当前 6 位拨码实际最大 63 */

/* 模块工作（传输模式）下的串口速度，必须和模块 AT+UART 设置、USART1 初值一致 */
#define LORA_BAUD_WORK  115200U
/* 配置模式固定 9600-8N1（手册 6.1 / 7 章），改不了 */
#define LORA_BAUD_CFG   9600U

/* 拨码值 -> ID（当前 6 位拨码，0~63；全 0 时按 LORA_ID_MIN） */
uint8_t Lora_IdFromDip(uint8_t dip);

/* 上电同步：读拨码、必要时改模块地址（内部会等模块自检，约 0.2~1.2 s） */
void Lora_Init(void);

/* 立即把模块地址切成 id（模块支持 0~127；当前 6 位拨码最大 63）。
   地址未变时直接返回 true，不动模块。
   成功返回 true；模块无应答/写失败返回 false（此时协议里的地址照旧生效）。 */
bool Lora_SetId(uint8_t id);

/* 模块内最近一次确认的地址；未知返回 0xFF */
uint8_t Lora_GetId(void);

/* 最近一次 Lora_SetId() 是否成功 */
bool Lora_LastOpOk(void);

#endif /* __LORA_H__ */
