/**
  ******************************************************************************
  * @file    key.c
  * @brief   按键 / 拨码开关扫描与消抖
  *
  * 扫描周期 KEY_TICK_MS(20ms)，连续 KEY_STABLE_CNT(3) 次一致才认为稳定，
  * 即约 60ms 消抖。稳定值变化时调用 OnKeyChanged() / OnDipChanged()。
  ******************************************************************************
  */

#include "key.h"
#include "lora.h"

/* 引脚映射：缺省有效电平为低（按键按下 / 拨码合上） */
typedef struct {
	GPIO_TypeDef *port;
	uint16_t      pin;
} gpio_pin_map_t;

/* 消抖状态 */
typedef struct {
	uint8_t value;      /* 消抖后的稳定值 */
	uint8_t raw;        /* 上一次原始采样值 */
	uint8_t stableCnt;  /* 连续一致次数 */
} debounce_t;

/* 按键引脚：按位顺序即 Key_GetValue() 的位序 */
static const gpio_pin_map_t keyPinMap[KEY_NUM] = {
	{ SW1_GPIO_Port,    SW1_Pin    },   /* bit0 */
	{ SW2_GPIO_Port,    SW2_Pin    },   /* bit1 */
	{ SW3_GPIO_Port,    SW3_Pin    },   /* bit2 */
	{ SW4_GPIO_Port,    SW4_Pin    },   /* bit3 */
	{ SELECT_GPIO_Port, SELECT_Pin },   /* bit4 摇杆自带按键 */
};

/* 拨码引脚：按位顺序即 Key_GetDip() 的位序 */
static const gpio_pin_map_t dipPinMap[DIP_NUM] = {
	{ TW1_GPIO_Port, TW1_Pin },   /* bit0 */
	{ TW2_GPIO_Port, TW2_Pin },   /* bit1 */
	{ TW3_GPIO_Port, TW3_Pin },   /* bit2 */
	{ TW4_GPIO_Port, TW4_Pin },   /* bit3 */
	{ TW5_GPIO_Port, TW5_Pin },   /* bit4 */
	{ TW6_GPIO_Port, TW6_Pin },   /* bit5 */
	{ TW7_GPIO_Port, TW7_Pin },   /* bit6 */
};

static uint8_t   s_keyValue = 0U;
static uint8_t   s_dipValue = 0U;
static debounce_t s_keyDeb = { 0U, 0U, 0U };
static debounce_t s_dipDeb = { 0U, 0U, 0U };

/* 读一组"低电平有效"的引脚，返回按位掩码 */
static uint8_t ReadActiveLowMask(const gpio_pin_map_t *map, uint8_t num)
{
	uint8_t mask = 0U;
	uint8_t i;

	for (i = 0U; i < num; i++) {
		if (HAL_GPIO_ReadPin(map[i].port, map[i].pin) == GPIO_PIN_RESET) {
			mask |= (uint8_t)(1U << i);
		}
	}
	return mask;
}

/* 连续 KEY_STABLE_CNT 次采样一致才更新稳定值 */
static void Debounce_Update(debounce_t *d, uint8_t raw)
{
	if (raw != d->raw) {
		d->raw       = raw;
		d->stableCnt = 0U;
		return;
	}

	if (d->stableCnt < KEY_STABLE_CNT) {
		d->stableCnt++;
	}
	if (d->stableCnt >= KEY_STABLE_CNT) {
		d->value = raw;
	}
}

static void Key_Update(void)
{
	uint8_t last = s_keyDeb.value;

	Debounce_Update(&s_keyDeb, ReadActiveLowMask(keyPinMap, KEY_NUM));
	s_keyValue = s_keyDeb.value;

	/* 只有稳定值真正变化时才回调，抖动不会触发 */
	if (s_keyValue != last) {
		OnKeyChanged(s_keyValue);
	}
}

static void Dip_Update(void)
{
	uint8_t last = s_dipDeb.value;

	Debounce_Update(&s_dipDeb, ReadActiveLowMask(dipPinMap, DIP_NUM));
	s_dipValue = s_dipDeb.value;

	/* 拨码值同时是通信地址，变化时通知上层（回调里可决定是否重新报地址） */
	if (s_dipValue != last) {
		OnDipChanged(s_dipValue);
	}
}

/* ===================== 对外接口 ===================== */

void Key_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	/* 摇杆自带按键是干接点，PA4 在 CubeMX 里是无上下拉，这里补上内部上拉 */
	GPIO_InitStruct.Pin  = SELECT_Pin;
	GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	GPIO_InitStruct.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(SELECT_GPIO_Port, &GPIO_InitStruct);

	s_keyValue   = 0U;
	s_dipValue   = 0U;
	s_keyDeb     = (debounce_t){ 0U, 0U, 0U };
	s_dipDeb     = (debounce_t){ 0U, 0U, 0U };
}

void Key_Poll(void)
{
	static uint32_t lastTick = 0U;
	uint32_t now = HAL_GetTick();

	if ((now - lastTick) < KEY_TICK_MS) {
		return;
	}
	lastTick = now;

	Key_Update();   /* 按键消抖 -> s_keyValue（变化时回调） */
	Dip_Update();   /* 拨码扫描 -> s_dipValue（变化时回调） */
}

uint8_t Key_GetValue(void)
{
	return s_keyValue;
}

uint8_t Key_GetDip(void)
{
	return s_dipValue;
}

uint8_t Key_GetDipRaw(void)
{
	return ReadActiveLowMask(dipPinMap, DIP_NUM);
}

/* ===================== 变化回调 ===================== */
/* 目前先留空，后续在这里补充业务逻辑（如单击/长按/组合键、地址变更指示等）。 */

void OnKeyChanged(uint8_t newKey)
{
	(void)newKey;
	/* TODO: 按键值变化处理，newKey 位定义：bit0~3=SW1~SW4，bit4=摇杆按键 */
}

void OnDipChanged(uint8_t newDip)
{
	/* 拨码即遥控器 ID：变化时立即把 LoRa 模块地址切过去（约 0.4~0.6 s，期间无线短暂停发）。
	   模块没应答时只影响模块层地址，协议帧里的"地址"字节照旧随拨码变化，通信不会断。 */
	(void)Lora_SetId(Lora_IdFromDip(newDip));
}
