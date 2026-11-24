/**
  ******************************************************************************
  * @file    led.h
  * @brief   单摇杆遥控器 LED 驱动（6 路 GPIO 直驱，无 74HC595、无 FreeRTOS）
  *
  * 硬件连接（原理图 V1.0）：
  *   3V3 --> 1K 限流电阻 --> LED 阳极 --> LED 阴极 --> MCU 引脚
  *   因此引脚输出【低电平】时 LED 点亮，输出高电平时熄灭。
  *
  *   LED1 = PB12   LED2 = PB13   LED3 = PB14
  *   LED4 = PB15   LED5 = PC13   LED6 = PC14
  *
  * 使用方式（裸机）：
  *   1. 上电调用一次 Led_Init();
  *   2. 主循环中每 10ms 调用一次 Led_Control();  (周期 = LED_TASK_DELAY)
  *   3. 需要指示灯状态时调用 Led_SetAction() / Led_On() / Led_Off() / Led_Toggle()，
  *      这些函数只改状态、不阻塞，真正的引脚输出由 Led_Control() 统一刷新。
  ******************************************************************************
  */

#ifndef __LED_H__
#define __LED_H__

#include "main.h"
#include <stdbool.h>

#define LED_MAX_NUM       6U      /* 板上 LED 数量 */
#define LED_TASK_DELAY    10U     /* Led_Control() 的调用周期(ms) */
#define LED_DEFAULT_FREQ  300U    /* 默认闪烁周期(ms) */

/* LED 编号，与原理图丝印一致 */
#define LED_1   0U
#define LED_2   1U
#define LED_3   2U
#define LED_4   3U
#define LED_5   4U
#define LED_6   5U

typedef enum {
	ALWAYS_OFF = 0,      /* 常灭 */
	ALWAYS_ON,           /* 常亮 */
	FLICKER,             /* 一直闪烁 */
	ONCE_FLICKER,        /* 闪烁 1 次后熄灭 */
	TWICE_FLICKER,       /* 闪烁 2 次后熄灭 */
	THR_FLICKER          /* 闪烁 3 次后熄灭 */
} LedActionMode;

typedef struct {
	LedActionMode action;     /* 当前动作 */
	uint16_t frequency;       /* 闪烁周期(ms) */
	uint16_t cycle;           /* 剩余翻转次数(仅有限次数闪烁使用) */
	uint8_t  blinkState;      /* 0: 无限闪烁  1: 闪烁 cycle 次后停止 */
	uint16_t count;           /* 周期计时 */
	uint8_t  state;           /* 当前亮灭状态 0: 灭  1: 亮 */
} _led_type;

/* 初始化：全部熄灭，清空动作 */
void Led_Init(void);

/* 周期调用：建议每 LED_TASK_DELAY(10ms) 调一次，内部完成闪烁/计数逻辑并直写引脚 */
void Led_Control(void);

/* 设置动作（默认闪烁周期 LED_DEFAULT_FREQ） */
void Led_SetAction(uint8_t index, LedActionMode action);

/* 设置动作（自定义闪烁周期与闪烁次数，times = 0 表示一直闪） */
void Led_SetActionEx(uint8_t index, LedActionMode action, uint16_t frequency, uint8_t times);

/* 直接点亮 / 熄灭 / 翻转 */
void Led_On(uint8_t index);
void Led_Off(uint8_t index);
void Led_Toggle(uint8_t index);

/* 全部熄灭 */
void Led_AllOff(void);

/* 查询当前是否点亮 */
bool Led_IsOn(uint8_t index);

#endif /* __LED_H__ */
