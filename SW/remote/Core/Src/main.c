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
#include "led.h"
#include "key.h"
#include "adc_sample.h"
#include "calib.h"
#include "command.h"
#include "lora.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* LED1 的三种状态（同一颗灯，按优先级抢用）：
 *   0 = 常亮（正常供电运行）
 *   1 = 1Hz 闪烁（电池剩余电量 <= 30%，提醒充电）
 *   2 = 100ms 快闪（处于配置/标定模式）
 * 只在状态变化时下发动作，否则每轮都调用 Led_SetActionEx() 会把闪烁计时清零、灯就不闪了。
 */
#define APP_LED1_NORMAL     0U
#define APP_LED1_LOW_BAT    1U
#define APP_LED1_CONFIG     2U

static void App_UpdateLeds(void)
{
	static uint8_t s_last = 0xFFU;   /* 0xFF = 还没设过，保证第一次一定下发 */
	uint8_t want;

	if (Command_IsConfigMode()) {
		want = APP_LED1_CONFIG;
	} else if (Adc_IsVbatLow()) {
		want = APP_LED1_LOW_BAT;
	} else {
		want = APP_LED1_NORMAL;
	}

	if (want == s_last) {
		return;
	}
	s_last = want;

	switch (want) {
	case APP_LED1_CONFIG:
		Led_SetActionEx(LED_1, FLICKER, 100U, 0U);    /* 快闪：正处配置模式 */
		break;
	case APP_LED1_LOW_BAT:
		Led_SetActionEx(LED_1, FLICKER, 1000U, 0U);   /* 1Hz 慢闪：电量不足，该充电了 */
		break;
	case APP_LED1_NORMAL:
	default:
		Led_SetAction(LED_1, ALWAYS_ON);              /* 常亮：供电正常 */
		break;
	}
}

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
  /* LED 初始化。LED1 = 运行/电量/配置模式指示，LED2 = AGV 工作模式，LED3 = 通信状态，
     三颗灯的动作分别由 App_UpdateLeds()（LED1）与 command.c（LED2/LED3）维护 */
  Led_Init();

  /* 按键 / 拨码初始化（摇杆自带按键在 CubeMX 里无上下拉，这里补内部上拉） */
  Key_Init();

  /* 启动 ADC 三通道连续扫描 + DMA 循环搬运 */
  Adc_Init();

  /* 从 Flash 读标定参数（读不到有效数据就用默认值） */
  Calib_Init();

  /* 通信协议初始化：启动 USART1 的 DMA + 空闲中断接收 */
  Command_Init();

  /* LoRa 模块地址 = 拨码值：上电按拨码同步一次（约 0.2~1.2 s，内部走 AT 配置模式） */
  Lora_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Led_Control();   /* LED 闪烁/计数调度，内部 10ms 自计时 */
    Adc_Poll();      /* ADC 采样滤波 + 电量估算，内部 10ms 自计时 */
    Key_Poll();      /* 按键/拨码扫描，内部 20ms 自计时 */
    Command_Poll();  /* 通信协议：组帧/收发/100ms 节拍/应答判定 */
    App_UpdateLeds();/* LED1：配置模式 > 低电提醒 > 常亮（状态变化时才下发） */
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
