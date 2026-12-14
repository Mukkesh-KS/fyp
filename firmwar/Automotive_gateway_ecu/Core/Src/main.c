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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "drv_can.h"
#include <string.h>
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
CAN_HandleTypeDef hcan1;

UART_HandleTypeDef huart2;

/* Definitions for CAN_Task */
osThreadId_t CAN_TaskHandle;
const osThreadAttr_t CAN_Task_attributes = {
  .name = "CAN_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Gateway_Task */
osThreadId_t Gateway_TaskHandle;
const osThreadAttr_t Gateway_Task_attributes = {
  .name = "Gateway_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Diagnostics_Tas */
osThreadId_t Diagnostics_TasHandle;
const osThreadAttr_t Diagnostics_Tas_attributes = {
  .name = "Diagnostics_Tas",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for HVIL_Task */
osThreadId_t HVIL_TaskHandle;
const osThreadAttr_t HVIL_Task_attributes = {
  .name = "HVIL_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal1,
};
/* Definitions for OTA_Task */
osThreadId_t OTA_TaskHandle;
const osThreadAttr_t OTA_Task_attributes = {
  .name = "OTA_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal6,
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CAN1_Init(void);
void StartCANTask(void *argument);
void StartGatewayTask(void *argument);
void StartDiagTask(void *argument);
void StartHVILTask(void *argument);
void StartOTATask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_USART2_UART_Init();
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */


  printf("CAN init state: %lu\r\n", (uint32_t)hcan1.State);
  printf("CAN init error: 0x%08lX\r\n", (unsigned long)hcan1.ErrorCode);

  /* USER CODE BEGIN 2 */
  printf("\r\n================================\r\n");
  printf(" AUTOMOTIVE GATEWAY ECU\r\n");
  printf(" STM32F446RE\r\n");
  printf("================================\r\n");
  printf("System booting...\r\n");
  HAL_StatusTypeDef canStartStatus = DRV_CAN_Init();

  printf("CAN start status: %d\r\n", (int)canStartStatus);
  printf("CAN state after start: %lu\r\n",
         (uint32_t)hcan1.State);
  printf("CAN error after start: 0x%08lX\r\n",
         (unsigned long)hcan1.ErrorCode);

  if (canStartStatus != HAL_OK)
  {
      Error_Handler();
  }
  /* CAN driver loopback test */
  uint8_t txData[8] = {
      0x11, 0x22, 0x33, 0x44,
      0x55, 0x66, 0x77, 0x88
  };

  uint8_t rxData[8] = {0};

  CAN_RxHeaderTypeDef rxHeader = {0};

  printf("[CAN TEST] Starting driver test...\r\n");

  if (DRV_CAN_Transmit(0x123U, txData, 8U) != HAL_OK)
  {
      printf("[CAN TEST] Transmit failed\r\n");
  }
  else if (DRV_CAN_Receive(&rxHeader, rxData, 100U) != HAL_OK)
  {
      printf("[CAN TEST] Receive failed or timed out\r\n");
  }
  else
  {
      printf("[CAN TEST] RX ID: 0x%03lX\r\n",
             (unsigned long)rxHeader.StdId);

      printf("[CAN TEST] Data: ");

      for (uint32_t i = 0; i < 8U; i++)
      {
          printf("%02X ", rxData[i]);
      }

      printf("\r\n");

      if ((rxHeader.StdId == 0x123U) &&
          (rxHeader.IDE == CAN_ID_STD) &&
          (rxHeader.RTR == CAN_RTR_DATA) &&
          (rxHeader.DLC == 8U) &&
          (memcmp(txData, rxData, 8U) == 0))
      {
          printf("[CAN TEST] PASS\r\n");
      }
      else
      {
          printf("[CAN TEST] FAIL: Frame mismatch\r\n");
      }
  }  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of CAN_Task */
  CAN_TaskHandle = osThreadNew(StartCANTask, NULL, &CAN_Task_attributes);

  /* creation of Gateway_Task */
  Gateway_TaskHandle = osThreadNew(StartGatewayTask, NULL, &Gateway_Task_attributes);

  /* creation of Diagnostics_Tas */
  Diagnostics_TasHandle = osThreadNew(StartDiagTask, NULL, &Diagnostics_Tas_attributes);

  /* creation of HVIL_Task */
  HVIL_TaskHandle = osThreadNew(StartHVILTask, NULL, &HVIL_Task_attributes);

  /* creation of OTA_Task */
  OTA_TaskHandle = osThreadNew(StartOTATask, NULL, &OTA_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 18;
  hcan1.Init.Mode = CAN_MODE_LOOPBACK;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_3TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = ENABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
  CAN_FilterTypeDef filter = {0};

  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000;
  filter.FilterIdLow = 0x0000;
  filter.FilterMaskIdHigh = 0x0000;
  filter.FilterMaskIdLow = 0x0000;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;
  filter.SlaveStartFilterBank = 14;

  if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
  {
      printf("[CAN TEST] Filter configuration failed\r\n");
      Error_Handler();
  }
  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ECU_LED_GPIO_Port, ECU_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ECU_LED_Pin */
  GPIO_InitStruct.Pin = ECU_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ECU_LED_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int __io_putchar(int ch){
	HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
	return ch;
}


/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartCANTask */
/**
  * @brief  Function implementing the CAN_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartCANTask */
void StartCANTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
	  printf("[CAN]          Running\r\n");
	  osDelay(1000);

  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartGatewayTask */
/**
* @brief Function implementing the Gateway_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGatewayTask */
void StartGatewayTask(void *argument)
{
  /* USER CODE BEGIN StartGatewayTask */
  /* Infinite loop */
  for(;;)
  {
	  HAL_GPIO_TogglePin(ECU_LED_GPIO_Port, ECU_LED_Pin);

	  printf("[GATEWAY]      Running\r\n");
	      osDelay(500);
  }
  /* USER CODE END StartGatewayTask */
}

/* USER CODE BEGIN Header_StartDiagTask */
/**
* @brief Function implementing the Diagnostics_Tas thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDiagTask */
void StartDiagTask(void *argument)
{
  /* USER CODE BEGIN StartDiagTask */
  /* Infinite loop */
  for(;;)
  {
	  printf("[DIAG]         Running\r\n");
	      osDelay(1000);
  }
  /* USER CODE END StartDiagTask */
}

/* USER CODE BEGIN Header_StartHVILTask */
/**
* @brief Function implementing the HVIL_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHVILTask */
void StartHVILTask(void *argument)
{
  /* USER CODE BEGIN StartHVILTask */
  /* Infinite loop */
  for(;;)
  {
	  printf("[HVIL]         Running\r\n");
	      osDelay(1000);
  }
  /* USER CODE END StartHVILTask */
}

/* USER CODE BEGIN Header_StartOTATask */
/**
* @brief Function implementing the OTA_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartOTATask */
void StartOTATask(void *argument)
{
  /* USER CODE BEGIN StartOTATask */
  /* Infinite loop */
  for(;;)
  {
	   printf("[OTA]          Running\r\n");
	    osDelay(1000);
  }
  /* USER CODE END StartOTATask */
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
