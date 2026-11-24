/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "led.h"
#include "filter.h"
#include "calib.h"
#include "proto.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 引脚映射：引脚低电平表示"有效"（按键按下 / 拨码合上） */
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
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_CH_X        0U      /* DMA 缓冲区下标：PA1 = 摇杆 X 轴 */
#define ADC_CH_Y        1U      /* PA2 = 摇杆 Y 轴 */
#define ADC_CH_VBAT     2U      /* PA3 = 电池电压 */
#define ADC_CH_NUM      3U

#define KEY_NUM         5U      /* SW1~SW4 + 摇杆按键(SELECT) */
#define DIP_NUM         7U      /* TW1~TW7 */

#define LED_TICK_MS     LED_TASK_DELAY   /* 10ms，LED 动作调度 */
#define ADC_TICK_MS     10U              /* ADC 采样 + 滤波 */
#define KEY_TICK_MS     20U              /* 按键/拨码扫描 */
#define KEY_STABLE_CNT  3U               /* 连续 3 次一致(60ms) 认为稳定 */
#define PRINT_TICK_MS   500U             /* 串口打印周期 */

#define ADC_FULL_SCALE  4095U            /* 12 位 ADC 满量程 */
#define ADC_VREF_MV     3300U            /* ADC 参考电压 3.3V */

/* 电池分压还原系数：R23=10K、R24=15K => 实际电压 = ADC 电压 * (10+15)/15 */
#define VBAT_RATIO_NUM   25U
#define VBAT_RATIO_DEN   15U

/* 1: 打开 500ms 的 ASCII 调试打印；0: 关闭。
   注意：USART1 现在跑二进制协议帧，ASCII 打印会和协议帧混在一条线上，
   接 AGV 联调时必须为 0，只有纯串口助手调试时才改成 1。 */
#define DEBUG_PRINT_EN   0U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ADC 的 DMA 句柄（adc.c 中定义），用于关掉 ADC DMA 中断 */
extern DMA_HandleTypeDef hdma_adc1;

/* DMA 循环采集缓冲区，顺序与 ADC 规则组一致：X / Y / VBAT */
static uint16_t adcDmaBuf[ADC_CH_NUM];

/* 三路 ADC 的去极值平均滤波器（Tools/filter.c） */
static CircleFilterIntBuf joyXFilter;
static CircleFilterIntBuf joyYFilter;
static CircleFilterIntBuf vbatFilter;

/* 最近一次的原始采样值与滤波值 */
static uint16_t adcRawX, adcRawY, adcRawVbat;
static int      adcFiltX = 0, adcFiltY = 0, adcFiltVbat = 0;

/* 按键值：bit0~3 = SW1~SW4，bit4 = 摇杆按键(SELECT)，1 = 按下 */
uint8_t keyValue = 0;

/* 拨码开关值：bit0~6 = TW1~TW7，1 = 拨码合上(引脚为低) */
uint8_t dipValue = 0;

/* 消抖中间状态 */
static debounce_t keyDeb = { 0U, 0U, 0U };
static debounce_t dipDeb = { 0U, 0U, 0U };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void JoystickKey_Init(void);
static void Adc_InitAndStart(void);
static void Adc_Update(void);
static void Key_Update(void);
static void Dip_Update(void);
static uint32_t Vbat_Mv(void);
#if DEBUG_PRINT_EN
static void Print_Report(void);
#endif

/* 按键/拨码变化回调（实现放在文件后面，先留空待补充业务逻辑） */
void OnKeyChanged(uint8_t newKey);
void OnDipChanged(uint8_t newDip);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 按键引脚：有效电平为低，按位顺序即 keyValue 的位序 */
static const gpio_pin_map_t keyPinMap[KEY_NUM] = {
	{ SW1_GPIO_Port,    SW1_Pin    },   /* bit0 */
	{ SW2_GPIO_Port,    SW2_Pin    },   /* bit1 */
	{ SW3_GPIO_Port,    SW3_Pin    },   /* bit2 */
	{ SW4_GPIO_Port,    SW4_Pin    },   /* bit3 */
	{ SELECT_GPIO_Port, SELECT_Pin },   /* bit4 摇杆自带按键 */
};

/* 拨码引脚：有效电平为低(合上)，按位顺序即 dipValue 的位序 */
static const gpio_pin_map_t dipPinMap[DIP_NUM] = {
	{ TW1_GPIO_Port, TW1_Pin },   /* bit0 */
	{ TW2_GPIO_Port, TW2_Pin },   /* bit1 */
	{ TW3_GPIO_Port, TW3_Pin },   /* bit2 */
	{ TW4_GPIO_Port, TW4_Pin },   /* bit3 */
	{ TW5_GPIO_Port, TW5_Pin },   /* bit4 */
	{ TW6_GPIO_Port, TW6_Pin },   /* bit5 */
	{ TW7_GPIO_Port, TW7_Pin },   /* bit6 */
};
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 摇杆自带按键是干接点，PA4 在 CubeMX 里是无上下拉，这里补上内部上拉 */
  JoystickKey_Init();

  /* LED 初始化，LED1 作运行指示灯(1Hz 闪烁) */
  Led_Init();
  Led_SetAction(LED_1, FLICKER);

  /* 启动 ADC 三通道连续扫描 + DMA 循环搬运 */
  Adc_InitAndStart();

  /* 从 Flash 读标定参数（读不到有效数据就用默认值） */
  Calib_Init();

  /* 通信协议初始化：启动 USART1 的 DMA + 空闲中断接收 */
  Proto_Init();

#if DEBUG_PRINT_EN
  printf("\r\n[Remote] boot ok, ADC=3CH/DMA-Circular, print period=%ums\r\n",
         (unsigned int)PRINT_TICK_MS);
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    {
      static uint32_t ledTick = 0U, adcTick = 0U, keyTick = 0U;
#if DEBUG_PRINT_EN
      static uint32_t printTick = 0U;
#endif
      uint32_t now = HAL_GetTick();
      proto_input_t in;

      if ((now - ledTick) >= LED_TICK_MS) {
        ledTick = now;
        Led_Control();            /* LED 闪烁/计数调度，直写引脚 */
      }
      if ((now - adcTick) >= ADC_TICK_MS) {
        adcTick = now;
        Adc_Update();             /* 读 DMA 缓冲区 -> 滤波 */
      }
      if ((now - keyTick) >= KEY_TICK_MS) {
        keyTick = now;
        Key_Update();             /* 按键消抖 -> keyValue（变化时回调） */
        Dip_Update();             /* 拨码扫描 -> dipValue（变化时回调） */
      }
#if DEBUG_PRINT_EN
      if ((now - printTick) >= PRINT_TICK_MS) {
        printTick = now;
        Print_Report();           /* 每 500ms 打印一次（会与协议帧混线，联调时关掉） */
      }
#endif

      /* 协议：组帧/收发/100ms 节拍/应答判定都在内部完成，越勤调用越好 */
      in.joyX   = Calib_MapX((uint16_t)adcFiltX);
      in.joyY   = Calib_MapY((uint16_t)adcFiltY);
      in.vbatMv = (uint16_t)Vbat_Mv();
      in.key    = keyValue;
      in.dip    = dipValue;
      in.rawX   = adcRawX;
      in.rawY   = adcRawY;
      in.filtX  = (int16_t)adcFiltX;
      in.filtY  = (int16_t)adcFiltY;
      Proto_Poll(&in);
    }
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* ===================== 摇杆自带按键 ===================== */
/* U1 的 SWITCH 引脚经 R5(10K) 接 PA4，是干接点，需要内部上拉才能稳定读到 */
static void JoystickKey_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  GPIO_InitStruct.Pin  = SELECT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SELECT_GPIO_Port, &GPIO_InitStruct);
}

/* ===================== ADC 采集 ===================== */
/* 用初值预填滤波窗口，避免 CircleFilter 前 10 次把 BSS 里的 0 算进平均 */
static void Filter_Preset(CircleFilterIntBuf *buf, int value)
{
  uint16_t i;

  buf->bmIndex = 0U;
  for (i = 0U; i < ADCBUFSIZE; i++) {
    buf->iBuf[i] = value;
  }
}

static void Adc_InitAndStart(void)
{
  /* F1 系列上电建议做一次 ADC 自校准 */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
    Error_Handler();
  }
  /* 3 通道连续扫描 + DMA 循环搬运：不使能 DMA 中断，主循环直接读缓冲区 */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adcDmaBuf, ADC_CH_NUM) != HAL_OK) {
    Error_Handler();
  }

  /* HAL_ADC_Start_DMA 内部会打开 DMA 的"传输完成/半传输"中断，
     而 CubeMX 里又把 DMA1_Channel1 的 NVIC 打开了。三通道连续采集大约
     每 20µs 就满一轮，若不关掉会变成每 20µs 进一次中断、把 CPU 打满
     （本工程只需要循环缓冲区里的最新值，根本不需要 DMA 中断）。 */
  __HAL_DMA_DISABLE_IT(&hdma_adc1, (DMA_IT_TC | DMA_IT_HT));

  HAL_Delay(2U);   /* 等 DMA 至少搬完一轮，缓冲区里才是有效采样值 */

  Filter_Preset(&joyXFilter, (int)adcDmaBuf[ADC_CH_X]);
  Filter_Preset(&joyYFilter, (int)adcDmaBuf[ADC_CH_Y]);
  Filter_Preset(&vbatFilter, (int)adcDmaBuf[ADC_CH_VBAT]);
}

static void Adc_Update(void)
{
  adcRawX    = adcDmaBuf[ADC_CH_X];
  adcRawY    = adcDmaBuf[ADC_CH_Y];
  adcRawVbat = adcDmaBuf[ADC_CH_VBAT];

  /* 去极值平均滤波：窗口 ADCBUFSIZE(10)，去掉最大最小后取 8 个的平均 */
  adcFiltX    = CircleFilter(&joyXFilter, (int)adcRawX);
  adcFiltY    = CircleFilter(&joyYFilter, (int)adcRawY);
  adcFiltVbat = CircleFilter(&vbatFilter, (int)adcRawVbat);
}

/* ===================== 按键 / 拨码 ===================== */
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

/* 连续 KEY_STABLE_CNT 次采样一致才更新稳定值（20ms 扫描一次 => 约 60ms 消抖） */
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
	uint8_t last = keyDeb.value;

	Debounce_Update(&keyDeb, ReadActiveLowMask(keyPinMap, KEY_NUM));
	keyValue = keyDeb.value;

	/* 只有稳定值真正变化时才回调，抖动不会触发 */
	if (keyValue != last) {
		OnKeyChanged(keyValue);
	}
}

static void Dip_Update(void)
{
	uint8_t last = dipDeb.value;

	Debounce_Update(&dipDeb, ReadActiveLowMask(dipPinMap, DIP_NUM));
	dipValue = dipDeb.value;

	/* 拨码值同时是通信地址，变化时通知上层（回调里可决定是否重新报地址） */
	if (dipValue != last) {
		OnDipChanged(dipValue);
	}
}

/* ===================== 按键 / 拨码 变化回调 ===================== */
/* 目前先留空，后续在这里补充业务逻辑（如单击/长按/组合键、地址变更指示等）。 */

void OnKeyChanged(uint8_t newKey)
{
	(void)newKey;
	/* TODO: 按键值变化处理，newKey 位定义：bit0~3=SW1~SW4，bit4=摇杆按键 */
}

void OnDipChanged(uint8_t newDip)
{
	(void)newDip;
	/* TODO: 拨码开关变化处理，newDip 即通信地址（1~127，0 会被按 1 处理） */
}

/* ===================== 电池电压 ===================== */
/* ADC 值 -> 电池实际电压(mV)。PA3 分压 R23=10K、R24=15K */
static uint32_t Vbat_Mv(void)
{
	uint32_t mv;

	mv = ((uint32_t)adcFiltVbat * ADC_VREF_MV) / ADC_FULL_SCALE;
	mv = (mv * VBAT_RATIO_NUM) / VBAT_RATIO_DEN;
	return mv;
}

/* ===================== 串口打印（调试用，默认关闭） ===================== */
#if DEBUG_PRINT_EN
/* 掩码转 '1'/'0' 字符串，最高位在左，方便对照丝印 */
static void Bits_To_Str(uint8_t mask, uint8_t num, char *out)
{
	uint8_t i;

	for (i = 0U; i < num; i++) {
		out[i] = (char)(((mask & (uint8_t)(1U << (num - 1U - i))) != 0U) ? '1' : '0');
	}
	out[num] = '\0';
}

static void Print_Report(void)
{
	char keyBits[KEY_NUM + 1U];
	char dipBits[DIP_NUM + 1U];
	uint32_t vbatMv;

	Bits_To_Str(keyValue, KEY_NUM, keyBits);
	Bits_To_Str(dipValue, DIP_NUM, dipBits);
	vbatMv = Vbat_Mv();

	printf("ADC X=%4d(%4d) Y=%4d(%4d) VBAT=%4d(%4d) %lumV | KEY=0x%02X[%s] | DIP=0x%02X[%s] | CFG=%d\r\n",
	         (int)adcRawX, adcFiltX,
	         (int)adcRawY, adcFiltY,
	         (int)adcRawVbat, adcFiltVbat,
	         (unsigned long)vbatMv,
	         (unsigned int)keyValue, keyBits,
	         (unsigned int)dipValue, dipBits,
	         (int)Proto_IsConfigMode());
}
#endif /* DEBUG_PRINT_EN */

/* printf 重定向：syscalls.c 里的 _write() 会逐字节调用 __io_putchar() */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1U, 100U);
  return ch;
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
