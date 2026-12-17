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

/* ===================== 电量估算 =====================
 * 单节 18650（3.7V 标称 / 4.2V 满充 / 3.0V 放空）的典型开路电压-SOC 曲线。
 * 表按电压降序排列，相邻两点之间线性插值。
 * 注意：这是开路电压曲线，带载时会低几十 mV，所以判定加了 500ms 去抖 + 5% 回差。
 */
typedef struct {
	uint16_t mv;
	uint8_t  pct;
} soc_point_t;

static const soc_point_t s_socTable[] = {
	{ 4200U, 100U },
	{ 4100U,  95U },
	{ 4060U,  90U },
	{ 3980U,  80U },
	{ 3920U,  70U },
	{ 3870U,  60U },
	{ 3820U,  50U },
	{ 3790U,  40U },
	{ 3750U,  30U },   /* 提醒充电点 */
	{ 3680U,  20U },
	{ 3550U,  10U },
	{ 3400U,   5U },
	{ 3000U,   0U },
};

#define SOC_TABLE_NUM  (sizeof(s_socTable) / sizeof(s_socTable[0]))

static uint8_t s_vbatPct = 100U;   /* 最近一次估算的剩余电量(%) */
static bool    s_vbatLow = false;  /* 低电标志（已去抖） */
static uint16_t s_lowCnt = 0U;     /* 低电判定的连续次数 */
static uint16_t s_okCnt  = 0U;     /* 恢复判定的连续次数 */

/* 电压 -> 剩余电量(%)：查表 + 线性插值 */
static uint8_t Soc_FromMv(uint16_t mv)
{
	uint16_t i;
	uint32_t span;
	uint32_t num;

	if (mv >= s_socTable[0].mv) {
		return 100U;
	}
	for (i = 1U; i < SOC_TABLE_NUM; i++) {
		if (mv >= s_socTable[i].mv) {
			span = (uint32_t)s_socTable[i - 1U].mv - (uint32_t)s_socTable[i].mv;
			if (span == 0U) {
				return s_socTable[i].pct;
			}
			num = ((uint32_t)mv - (uint32_t)s_socTable[i].mv) *
			      (uint32_t)(s_socTable[i - 1U].pct - s_socTable[i].pct);
			return (uint8_t)(s_socTable[i].pct + (uint8_t)(num / span));
		}
	}
	return 0U;
}

/* 低电判定：<=30% 报警，>=35% 解除，两种翻转都要连续 500ms 才认 */
static void Battery_UpdateLow(void)
{
	uint8_t pct = Soc_FromMv(Adc_GetVbatMv());

	s_vbatPct = pct;

	if (!s_vbatLow) {
		if (pct <= VBAT_SOC_LOW_PCT) {
			if (++s_lowCnt >= VBAT_LOW_DEBOUNCE_CNT) {
				s_vbatLow = true;
				s_lowCnt  = 0U;
				s_okCnt   = 0U;
			}
		} else {
			s_lowCnt = 0U;
		}
	} else {
		if (pct >= VBAT_SOC_RECOVER_PCT) {
			if (++s_okCnt >= VBAT_LOW_DEBOUNCE_CNT) {
				s_vbatLow = false;
				s_okCnt   = 0U;
				s_lowCnt  = 0U;
			}
		} else {
			s_okCnt = 0U;
		}
	}
}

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

	s_rawX    = s_dmaBuf[ADC_CH_X];
	s_rawY    = s_dmaBuf[ADC_CH_Y];
	s_rawVbat = s_dmaBuf[ADC_CH_VBAT];

	/* 去极值平均滤波：窗口 ADCBUFSIZE(10)，去掉最大最小后取 8 个的平均 */
	s_filtX    = CircleFilter(&s_joyXFilter, (int)s_rawX);
	s_filtY    = CircleFilter(&s_joyYFilter, (int)s_rawY);
	s_filtVbat = CircleFilter(&s_vbatFilter, (int)s_rawVbat);

	Battery_UpdateLow();   /* 电量估算 + 低电判定（去抖后的结果给 LED1 用） */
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

uint8_t Adc_GetVbatPercent(void)
{
	return s_vbatPct;
}

bool Adc_IsVbatLow(void)
{
	return s_vbatLow;
}
