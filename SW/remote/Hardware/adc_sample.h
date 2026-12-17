/**
  ******************************************************************************
  * @file    adc_sample.h
  * @brief   三通道 ADC 循环采样：摇杆 X / 摇杆 Y / 电池电压
  *
  * 使用方式：
  *   1. MX_ADC1_Init() 之后调用一次 Adc_Init()；
  *   2. 主循环不断调用 Adc_Poll()，内部按 ADC_TICK_MS(10ms) 自计时采样滤波；
  *   3. 通过 Adc_GetXxx() 取原始值 / 滤波值 / 电池电压。
  ******************************************************************************
  */

#ifndef __ADC_SAMPLE_H__
#define __ADC_SAMPLE_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ===================== 电量判定参数（单节 18650 / 3.7V 锂电） =====================
 * 剩余电量用开路电压查表估算（见 adc_sample.c 的 s_socTable），
 * 阈值按"剩余 30% 提醒充电"设定，带 5% 回差和 500ms 去抖，避免 LED 在临界点反复闪。
 * 想改提醒点只动这三个宏即可。
 */
#define VBAT_SOC_LOW_PCT       30U   /* 剩余电量 <= 30% 判为低电，触发 LED1 1Hz 闪烁 */
#define VBAT_SOC_RECOVER_PCT   35U   /* 回升到 >= 35% 才解除低电（回差，防止临界抖动） */
#define VBAT_LOW_DEBOUNCE_CNT  50U   /* 连续 50 次(10ms)判定一致才翻转状态，约 500ms */

/* 上电初始化：ADC 自校准 + DMA 循环采集 + 滤波器预填 */
void Adc_Init(void);

/* 周期调用：内部按 ADC_TICK_MS 自计时，读 DMA 缓冲区并做去极值平均滤波 */
void Adc_Poll(void);

/* 最近一次原始 ADC 值 */
uint16_t Adc_GetRawX(void);
uint16_t Adc_GetRawY(void);
uint16_t Adc_GetRawVbat(void);

/* 滤波后的 ADC 值 */
int16_t Adc_GetFiltX(void);
int16_t Adc_GetFiltY(void);
int16_t Adc_GetFiltVbat(void);

/* 电池实际电压(mV)，已按 R23/R24 分压还原 */
uint16_t Adc_GetVbatMv(void);

/* 电池剩余电量估算(0~100%)，按开路电压查表线性插值 */
uint8_t Adc_GetVbatPercent(void);

/* 是否低电（<= VBAT_SOC_LOW_PCT，带回差与去抖）：主循环用它驱动 LED1 提醒充电 */
bool Adc_IsVbatLow(void);

#endif /* __ADC_SAMPLE_H__ */
