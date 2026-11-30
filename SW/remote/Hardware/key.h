/**
  ******************************************************************************
  * @file    key.h
  * @brief   按键 / 拨码开关扫描与消抖
  *
  * 硬件约定：
  *   - SW1~SW4、SELECT（摇杆自带按键）低电平有效；
  *   - TW1~TW6 拨码合上时引脚为低电平（当前硬件为 6 档，TW7 后续从 PCB 去掉）。
  *
  * 使用方式：
  *   1. 上电调用一次 Key_Init()；
  *   2. 主循环不断调用 Key_Poll()，内部按 KEY_TICK_MS 自计时扫描；
  *   3. 用 Key_GetValue() / Key_GetDip() 取当前稳定值。
  ******************************************************************************
  */

#ifndef __KEY_H__
#define __KEY_H__

#include "main.h"
#include <stdint.h>

#define KEY_NUM         5U      /* SW1~SW4 + 摇杆按键(SELECT) */
#define DIP_NUM         6U      /* TW1~TW6（当前 6 档拨码；TW7 后续从 PCB 去掉） */

#define KEY_TICK_MS     20U     /* 按键/拨码扫描周期 */
#define KEY_STABLE_CNT  3U      /* 连续 3 次一致(60ms) 认为稳定 */

/* 初始化：摇杆按键补内部上拉，清空消抖状态 */
void Key_Init(void);

/* 周期调用：内部按 KEY_TICK_MS 自计时，完成消抖与变化回调 */
void Key_Poll(void);

/* 当前稳定按键值：bit0~3 = SW1~SW4，bit4 = 摇杆按键，1 = 按下 */
uint8_t Key_GetValue(void);

/* 当前稳定拨码值：bit0~5 = TW1~TW6，1 = 拨码合上（有效范围 0~63） */
uint8_t Key_GetDip(void);

/* 直接读拨码引脚（不做消抖）：上电瞬间就要用，因为消抖要 60ms 才出稳定值 */
uint8_t Key_GetDipRaw(void);

/* 变化回调：在 key.c 中留空，业务逻辑在此补充 */
void OnKeyChanged(uint8_t newKey);
void OnDipChanged(uint8_t newDip);

#endif /* __KEY_H__ */
