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
#include <stdint.h>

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

#endif /* __ADC_SAMPLE_H__ */
