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
#include "dma.h"
#include "gpio.h"
#include "spi.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "attitude.h"
#include "bno085_stm32_port.h"

#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  BNO085_STARTING,
  BNO085_WAITING_FOR_ACCURACY,
  BNO085_READY,
  BNO085_START_FAILED
} BNO085_AppStatus;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BNO085_REPORT_INTERVAL_US 20000UL
#define BNO085_ACCURACY_LOG_INTERVAL_MS 2000U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile BNO085_Rotation bno085_initial;
volatile BNO085_AppStatus bno085_status = BNO085_STARTING;

static BNO085_Device bno085;
static Attitude_Filter attitude;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if defined(__CC_ARM) || defined(__ARMCC_VERSION)
#if defined(__CC_ARM)
#pragma import(__use_no_semihosting)
#else
__asm(".global __use_no_semihosting");
#endif

#if !defined(__STRICT_ANSI__) || __FILE_INCOMPLETE
struct __FILE
{
  int handle;
};
#endif

FILE __stdout;

void _sys_exit(int status)
{
  (void)status;
  for (;;)
  {
  }
}

void _ttywrch(int ch)
{
  (void)fputc(ch, &__stdout);
}
#endif

int fputc(int ch, FILE *stream)
{
  uint8_t byte = (uint8_t)ch;

  (void)stream;
  return HAL_UART_Transmit(&huart1, &byte, 1U, 20U) == HAL_OK ? byte : EOF;
}

static void OnGyroReport(void *context, const BNO085_Gyroscope *sample)
{
  Attitude_Filter *filter = context;

  /* 驱动已将角速度转换为 °/s，直接交给独立的姿态解算模块。 */
  Attitude_UpdateGyro(filter, sample->x_dps, sample->y_dps, sample->z_dps, sample->timestamp_ms);
}

static void SendFireWater(const BNO085_Rotation *sample, const Attitude_Quaternion *rotation)
{
  static char frame[128];
  const uint32_t sample_tick = HAL_GetTick();
  Attitude_Estimate estimate;
  int frame_length;

  if (!Attitude_Update(&attitude, rotation, sample->accuracy, sample_tick, &estimate) ||
      HAL_UART_GetState(&huart1) != HAL_UART_STATE_READY)
  {
    return;
  }

  /* FireWater 通道依次为四元数、三个角度、精度、毫秒时间戳、原始航向、静止状态、滤波航向。 */
  frame_length = snprintf(frame, sizeof(frame),
                          "bno085:%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%u,%lu,%.4f,%d,%.4f\n",
                          (double)sample->w, (double)sample->x, (double)sample->y,
                          (double)sample->z, (double)estimate.roll_deg,
                          (double)estimate.pitch_deg, (double)estimate.yaw_deg,
                          (unsigned int)sample->accuracy, (unsigned long)sample_tick,
                          (double)estimate.raw_yaw_deg, (int)estimate.stationary,
                          (double)estimate.filtered_yaw_deg);
  if (frame_length > 0 && (size_t)frame_length < sizeof(frame))
  {
    (void)HAL_UART_Transmit_DMA(&huart1, (const uint8_t *)frame, (uint16_t)frame_length);
  }
}

static void HandleRotationSample(const BNO085_Rotation *sample)
{
  const Attitude_Quaternion rotation = {sample->w, sample->x, sample->y, sample->z};
  static uint32_t last_accuracy_log;

  if (bno085_status != BNO085_READY)
  {
    if (sample->accuracy < ATTITUDE_MIN_HEADING_ACCURACY)
    {
      const uint32_t now = HAL_GetTick();
      if (bno085_status != BNO085_WAITING_FOR_ACCURACY ||
          now - last_accuracy_log >= BNO085_ACCURACY_LOG_INTERVAL_MS)
      {
        printf("BNO085 waiting for accuracy >= %u (current=%u)\r\n",
               (unsigned int)ATTITUDE_MIN_HEADING_ACCURACY, (unsigned int)sample->accuracy);
        last_accuracy_log = now;
      }
      bno085_status = BNO085_WAITING_FOR_ACCURACY;
      return;
    }

    if (!Attitude_SetReference(&attitude, &rotation))
    {
      bno085_status = BNO085_WAITING_FOR_ACCURACY;
      return;
    }
    bno085_initial = *sample;
    bno085_status = BNO085_READY;
    printf("BNO085 initial: w=%.5f x=%.5f y=%.5f z=%.5f accuracy=%u\r\n",
           (double)sample->w, (double)sample->x, (double)sample->y, (double)sample->z,
           (unsigned int)sample->accuracy);
  }
  SendFireWater(sample, &rotation);
}

static const char *StartErrorText(BNO085_Result result)
{
  switch (result)
  {
    case BNO085_ADVERTISEMENT_TIMEOUT:
      return "timeout waiting for SHTP advertisement";
    case BNO085_CONFIG_TIMEOUT:
      return "timeout waiting for startup INT after advertisement";
    case BNO085_FEATURE_RESPONSE_TIMEOUT:
      return "Set Feature sent, no acknowledgement or Rotation Vector";
    case BNO085_ROTATION_TIMEOUT:
      return "timeout waiting for Rotation Vector";
    case BNO085_SPI_ERROR:
      return "SPI transfer failed";
    case BNO085_PACKET_ERROR:
      return "invalid SHTP packet header";
    default:
      return "unexpected status";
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
  BNO085_Rotation sample;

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
  MX_USART1_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  /* 移植时用目标平台提供的端口替换 STM32 DMA 适配。 */
  const BNO085_SpiPort port = BNO085_STM32_CreatePort(&hspi1);
  if (BNO085_Init(&bno085, &port, BNO085_REPORT_INTERVAL_US) != BNO085_OK)
  {
    Error_Handler();
  }
  BNO085_SetGyroHandler(&bno085, OnGyroReport, &attitude);

  printf("BNO085 SPI1 startup\r\n");
  for (uint8_t attempt = 1U; attempt <= 3U; ++attempt)
  {
    BNO085_Result result;

    Attitude_Init(&attitude);
    result = BNO085_Start(&bno085, &sample);
    if (result == BNO085_OK)
    {
      bno085_status = BNO085_STARTING;
      HandleRotationSample(&sample);
      break;
    }
    bno085_status = BNO085_START_FAILED;
    printf("BNO085 attempt %u failed: %s\r\n", (unsigned int)attempt, StartErrorText(result));
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (bno085_status != BNO085_START_FAILED && BNO085_Poll(&bno085, &sample) == BNO085_OK)
    {
      HandleRotationSample(&sample);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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

#ifdef  USE_FULL_ASSERT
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
