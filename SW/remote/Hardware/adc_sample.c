/**
  ******************************************************************************
  * @file    adc_sample.c
  * @brief   三通道 ADC 循环采样：摇杆 X / 摇杆 Y / 电池电压
  *
  * ADC1 规则组顺序：X(PA1) -> Y(PA2) -> VBAT(PA3)，由 DMA 循环搬运到缓冲区。
  * 采样值做去极值平均滤波（Tools/filter.c），主循环按 10ms 取一次最新结果。
  ******************************************************************************
  */

#include "adc_sample.h"
#include "adc.h"        /* Core/Inc/adc.h：hadc1 */
#include "filter.h"

/* DMA 句柄（Core/Src/adc.c 中定义） */
extern DMA_HandleTypeDef hdma_adc1;

/* DMA 缓冲区下标：顺序与 ADC 规则组一致 */
#define ADC_CH_X          0U
#define ADC_CH_Y          1U
#define ADC_CH_VBAT       2U
#define ADC_CH_NUM        3U

#define ADC_TICK_MS       10U      /* 采样 + 滤波周期 */
#define ADC_FULL_SCALE    4095U    /* 12 位 ADC 满量程 */
#define ADC_VREF_MV       3300U    /* ADC 参考电压 3.3V */

/* 电池分压还原系数：R23=10K、R24=15K => 实际电压 = ADC 电压 * (10+15)/15 */
#define VBAT_RATIO_NUM    25U
#define VBAT_RATIO_DEN    15U

/* DMA 循环采集缓冲区：X / Y / VBAT */
static uint16_t s_dmaBuf[ADC_CH_NUM];

/* 三路 ADC 的去极值平均滤波器（Tools/filter.c） */
static CircleFilterIntBuf s_joyXFilter;
static CircleFilterIntBuf s_joyYFilter;
static CircleFilterIntBuf s_vbatFilter;

/* 最近一次的原始采样值与滤波值 */
static uint16_t s_rawX, s_rawY, s_rawVbat;
static int      s_filtX, s_filtY, s_filtVbat;

/* 用初值预填滤波窗口，避免 CircleFilter 前 10 次把 BSS 里的 0 算进平均 */
static void Filter_Preset(CircleFilterIntBuf *buf, int value)
{
	uint16_t i;

	buf->bmIndex = 0U;
	for (i = 0U; i < ADCBUFSIZE; i++) {
		buf->iBuf[i] = value;
	}
}

void Adc_Init(void)
{
	/* F1 系列上电建议做一次 ADC 自校准 */
	if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
		Error_Handler();
	}
	/* 3 通道连续扫描 + DMA 循环搬运：主循环直接读缓冲区，不使能 DMA 中断 */
	if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_dmaBuf, ADC_CH_NUM) != HAL_OK) {
		Error_Handler();
	}

	/* HAL_ADC_Start_DMA 内部会打开 DMA 的传输完成/半传输中断，
	   而 CubeMX 里又把 DMA1_Channel1 的 NVIC 打开了。三通道连续采集大约
	   每 20µs 就满一轮，若不关掉会变成每 20µs 进一次中断、把 CPU 打满
	   （本工程只需要循环缓冲区里的最新值，根本不需要 DMA 中断）。 */
	__HAL_DMA_DISABLE_IT(&hdma_adc1, (DMA_IT_TC | DMA_IT_HT));

	HAL_Delay(2U);   /* 等 DMA 至少搬完一轮，缓冲区里才是有效采样值 */

	Filter_Preset(&s_joyXFilter,  (int)s_dmaBuf[ADC_CH_X]);
	Filter_Preset(&s_joyYFilter,  (int)s_dmaBuf[ADC_CH_Y]);
	Filter_Preset(&s_vbatFilter,  (int)s_dmaBuf[ADC_CH_VBAT]);
}

void Adc_Poll(void)
{
	static uint32_t lastTick = 0U;
	uint32_t now = HAL_GetTick();

	if ((now - lastTick) < ADC_TICK_MS) {
		return;
	}
	lastTick = now;

	s_rawY    = s_dmaBuf[ADC_CH_X];
	s_rawX    = s_dmaBuf[ADC_CH_Y];
	s_rawVbat = s_dmaBuf[ADC_CH_VBAT];

	/* 去极值平均滤波：窗口 ADCBUFSIZE(10)，去掉最大最小后取 8 个的平均 */
	s_filtX    = CircleFilter(&s_joyXFilter, (int)s_rawX);
	s_filtY    = CircleFilter(&s_joyYFilter, (int)s_rawY);
	s_filtVbat = CircleFilter(&s_vbatFilter, (int)s_rawVbat);
}

uint16_t Adc_GetRawX(void)
{
	return s_rawX;
}

uint16_t Adc_GetRawY(void)
{
	return s_rawY;
}

uint16_t Adc_GetRawVbat(void)
{
	return s_rawVbat;
}

int16_t Adc_GetFiltX(void)
{
	return (int16_t)s_filtX;
}

int16_t Adc_GetFiltY(void)
{
	return (int16_t)s_filtY;
}

int16_t Adc_GetFiltVbat(void)
{
	return (int16_t)s_filtVbat;
}

uint16_t Adc_GetVbatMv(void)
{
	uint32_t mv;

	mv = ((uint32_t)s_filtVbat * ADC_VREF_MV) / ADC_FULL_SCALE;
	mv = (mv * VBAT_RATIO_NUM) / VBAT_RATIO_DEN;
	return (uint16_t)mv;
}
