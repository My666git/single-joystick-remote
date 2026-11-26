/**
  ******************************************************************************
  * @file    led.c
  * @brief   单摇杆遥控器 LED 驱动：6 路 GPIO 直驱，非阻塞动作调度
  *
  * 说明：
  *   - 不依赖 74HC595，不依赖 FreeRTOS 队列，所有状态保存在 ledTypes[] 中；
  *   - Led_Control() 由主循环按 10ms 节拍调用，内部按 frequency 计翻转时刻；
  *   - 引脚为低电平点亮（3V3 -> 1K -> LED -> 引脚）。
  ******************************************************************************
  */

#include "led.h"

/* 引脚映射表：索引即 LED 编号 */
typedef struct {
	GPIO_TypeDef *port;
	uint16_t      pin;
}gpio_map_t;

gpio_map_t ledPinMap[LED_MAX_NUM] = {
	{ LED1_GPIO_Port, LED1_Pin },
	{ LED2_GPIO_Port, LED2_Pin },
	{ LED3_GPIO_Port, LED3_Pin },
	{ LED4_GPIO_Port, LED4_Pin },
	{ LED5_GPIO_Port, LED5_Pin },
	{ LED6_GPIO_Port, LED6_Pin },
};

/* 每颗 LED 的当前动作状态 */
static _led_type ledTypes[LED_MAX_NUM];

/* 引脚输出：低电平点亮 */
static void Led_Write(uint8_t index, bool on)
{
	if (index >= LED_MAX_NUM) {
		return;
	}
	HAL_GPIO_WritePin(ledPinMap[index].port,
	                  ledPinMap[index].pin,
	                  on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* 初始化：全部熄灭 */
void Led_Init(void)
{
	uint8_t i;

	for (i = 0U; i < LED_MAX_NUM; i++) {
		ledTypes[i].action     = ALWAYS_OFF;
		ledTypes[i].frequency  = 0U;
		ledTypes[i].cycle      = 0U;
		ledTypes[i].blinkState = 0U;
		ledTypes[i].count      = 0U;
		ledTypes[i].state      = 0U;
		Led_Write(i, false);
	}
}

void Led_SetActionEx(uint8_t index, LedActionMode action, uint16_t frequency, uint8_t times)
{
	_led_type *led;

	if (index >= LED_MAX_NUM) {
		return;
	}
	led = &ledTypes[index];

	if (frequency == 0U) {
		frequency = LED_DEFAULT_FREQ;
	}

	/* 先清掉旧的计时/计数状态 */
	led->frequency  = frequency;
	led->count      = 0U;
	led->cycle      = 0U;
	led->blinkState = 0U;

	switch (action) {
	case ALWAYS_OFF:
	case ALWAYS_ON:
		led->action = action;
		break;

	case FLICKER:
		led->action     = FLICKER;
		led->blinkState = (times == 0U) ? 0U : 1U;
		led->cycle      = (uint16_t)(times * 2U);   /* 亮、灭各占半个周期 */
		break;

	case ONCE_FLICKER:
	case TWICE_FLICKER:
	case THR_FLICKER:
	default:
		led->action     = FLICKER;
		led->blinkState = 1U;
		led->cycle      = (uint16_t)(((times == 0U) ? 1U : times) * 2U);
		break;
	}
}

void Led_SetAction(uint8_t index, LedActionMode action)
{
	uint8_t times = 0U;

	if (action == ONCE_FLICKER) {
		times = 1U;
	} else if (action == TWICE_FLICKER) {
		times = 2U;
	} else if (action == THR_FLICKER) {
		times = 3U;
	}

	Led_SetActionEx(index, action, LED_DEFAULT_FREQ, times);
}

/* 周期调度：主循环频繁调用，内部按 LED_TASK_DELAY 自计时 */
void Led_Control(void)
{
	static uint32_t s_lastTick = 0U;
	uint32_t now = HAL_GetTick();
	uint8_t i;

	if ((now - s_lastTick) < LED_TASK_DELAY) {
		return;
	}
	s_lastTick = now;

	for (i = 0U; i < LED_MAX_NUM; i++) {
		_led_type *led = &ledTypes[i];
		uint16_t   half;

		switch (led->action) {
		case ALWAYS_OFF:
			if (led->state != 0U) {
				led->state = 0U;
				Led_Write(i, false);
			}
			break;

		case ALWAYS_ON:
			if (led->state == 0U) {
				led->state = 1U;
				Led_Write(i, true);
			}
			break;

		case FLICKER:
			half = led->frequency / 2U;
			if (half < LED_TASK_DELAY) {
				half = LED_TASK_DELAY;    /* 防止周期小于调度周期时抖动 */
			}

			led->count = (uint16_t)(led->count + LED_TASK_DELAY);
			if (led->count < half) {
				break;
			}
			led->count = 0U;

			/* 次数已经用完，直接灭 */
			if ((led->blinkState != 0U) && (led->cycle == 0U)) {
				led->action = ALWAYS_OFF;
				led->state  = 0U;
				Led_Write(i, false);
				break;
			}

			led->state ^= 1U;
			Led_Write(i, (led->state != 0U));

			if (led->blinkState != 0U) {
				if (led->cycle > 0U) {
					led->cycle--;
				}
				if (led->cycle == 0U) {
					/* 亮灭各翻转一次算一组，最后一组结束后熄灭 */
					led->action = ALWAYS_OFF;
					led->state  = 0U;
					Led_Write(i, false);
				}
			}
			break;

		default:
			break;
		}
	}
}

void Led_On(uint8_t index)
{
	Led_SetActionEx(index, ALWAYS_ON, 0U, 0U);
}

void Led_Off(uint8_t index)
{
	Led_SetActionEx(index, ALWAYS_OFF, 0U, 0U);
}

void Led_Toggle(uint8_t index)
{
	bool target;

	if (index >= LED_MAX_NUM) {
		return;
	}
	target = (ledTypes[index].state == 0U);
	ledTypes[index].action = target ? ALWAYS_ON : ALWAYS_OFF;
	ledTypes[index].state  = target ? 1U : 0U;
	Led_Write(index, target);
}

void Led_AllOff(void)
{
	uint8_t i;

	for (i = 0U; i < LED_MAX_NUM; i++) {
		Led_Off(i);
	}
}

bool Led_IsOn(uint8_t index)
{
	if (index >= LED_MAX_NUM) {
		return false;
	}
	return (ledTypes[index].state != 0U);
}
