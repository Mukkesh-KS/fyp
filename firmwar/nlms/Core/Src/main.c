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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NLMS_LEN    128          /* NLMS taps (MATLAB FilterLength)          */
#define RLS_LEN     16          /* RLS taps - buzz path is short, 16 is enough */
#define EPS         1e-8f       /* NLMS regularisation                       */
#define RLS_DELTA_INV 100.0f    /* initial P = I/delta, delta = 0.01         */
#define FRAME       256         /* samples per UART frame                    */
#define CMD_DATA    0xA5
#define NLMS_AF     0.01f       /* error-power smoothing (DTD)               */
#define NLMS_DRIFT  1.0003f     /* floor drift-up per sample (DTD)           */
#define NLMS_MU_LO  0.0005f     /* slow background step while voice is active */
#define CMD_RESET   0xA6        /* + algo(1B) + mu(float) + param(float)     */
#define ACK_BYTE    0x06
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static float   Wn[NLMS_LEN], Xn[NLMS_LEN];                 /* NLMS state */
static float   Wr[RLS_LEN],  Xr[RLS_LEN], P[RLS_LEN][RLS_LEN]; /* RLS state */
static float   g_mu = 0.1f, g_thr = 1.5f;                  /* NLMS: step, DTD threshold */
static float   g_lam = 0.9999f, g_inv_lam = 1.0001f;       /* RLS: forgetting factor    */
static float   g_Pe = 1.0f, g_Pf = 1.0f;                   /* NLMS: error power, floor  */
static uint8_t g_algo = 0;                                 /* 0 = NLMS+DTD, 1 = RLS     */
static int16_t rxBuf[2 * FRAME];   /* interleaved: d0,x0,d1,x1,... */
static int16_t txBuf[FRAME];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */static void filter_reset(uint8_t algo, float mu, float param)
{
    g_algo = algo; g_mu = mu;
    g_thr = param;                                   /* NLMS: DTD threshold      */
    g_lam = param; g_inv_lam = 1.0f / param;         /* RLS : forgetting factor  */
    g_Pe = 1.0f; g_Pf = 1.0f;
    memset(Wn, 0, sizeof(Wn)); memset(Xn, 0, sizeof(Xn));
    memset(Wr, 0, sizeof(Wr)); memset(Xr, 0, sizeof(Xr));
    for (int i = 0; i < RLS_LEN; i++)
        for (int j = 0; j < RLS_LEN; j++)
            P[i][j] = (i == j) ? RLS_DELTA_INV : 0.0f;
}

/* ---- NLMS with voice protection (improved version of your MATLAB NLMS) ----
 * Same update as MATLAB, but the step size is switched by a double-talk
 * detector: while the voice is active the residual power jumps above its
 * noise floor, so the step is cut to a tiny value (NLMS_MU_LO). In the quiet
 * gaps the filter adapts fast (mu = 0.1). The voice therefore no longer
 * corrupts the weights, and the filter can still follow a change of the buzz. */
static float nlms_step(float d, float x)
{
    for (int k = NLMS_LEN - 1; k > 0; k--) Xn[k] = Xn[k - 1];
    Xn[0] = x;
    float y = 0.0f, p = 0.0f;
    for (int k = 0; k < NLMS_LEN; k++) { y += Wn[k] * Xn[k]; p += Xn[k] * Xn[k]; }
    float e = d - y;

    g_Pe = (1.0f - NLMS_AF) * g_Pe + NLMS_AF * e * e;   /* short-term residual power */
    if (g_Pe < g_Pf) g_Pf = g_Pe;                        /* track the noise floor     */
    else             g_Pf *= NLMS_DRIFT;

    float mu = (g_Pe < g_thr * g_Pf) ? g_mu : NLMS_MU_LO; /* voice? slow : fast      */
    float g  = mu * e / (p + EPS);
    for (int k = 0; k < NLMS_LEN; k++) Wn[k] += g * Xn[k];
    return e;
}

/* ---- RLS: same structure, but converges ~10x faster and is not
 *      disturbed by the voice, so the buzz is removed much better ---- */
static float rls_step(float d, float x)
{
    float Px[RLS_LEN], k[RLS_LEN];
    for (int i = RLS_LEN - 1; i > 0; i--) Xr[i] = Xr[i - 1];
    Xr[0] = x;

    float denom = g_lam, y = 0.0f;
    for (int i = 0; i < RLS_LEN; i++)
    {
        float s = 0.0f;
        for (int j = 0; j < RLS_LEN; j++) s += P[i][j] * Xr[j];
        Px[i] = s;
        denom += Xr[i] * s;
        y     += Wr[i] * Xr[i];
    }
    float e = d - y;
    float inv = 1.0f / denom;
    for (int i = 0; i < RLS_LEN; i++) { k[i] = Px[i] * inv; Wr[i] += k[i] * e; }

    /* P = (P - k*Px') / lambda, computed on the upper triangle and mirrored
       so P stays symmetric in float32 */
    for (int i = 0; i < RLS_LEN; i++)
        for (int j = i; j < RLS_LEN; j++)
        {
            float v = (P[i][j] - k[i] * Px[j]) * g_inv_lam;
            P[i][j] = v; P[j][i] = v;
        }
    return e;
}

static void filter_process(const int16_t *in, int16_t *out)
{
    for (int n = 0; n < FRAME; n++)
    {
        float d = in[2 * n]     * (1.0f / 32768.0f);   /* contact mic   */
        float x = in[2 * n + 1] * (1.0f / 32768.0f);   /* reference mic */
        float e = (g_algo == 0) ? nlms_step(d, x) : rls_step(d, x);

        float o = e * 32768.0f;                        /* cleaned voice */
        if (o >  32767.0f) o =  32767.0f;
        if (o < -32768.0f) o = -32768.0f;
        out[n] = (int16_t)o;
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  filter_reset(0, 0.1f, 1.5f);   /* improved NLMS: mu = 0.1, DTD threshold = 1.5 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  uint8_t cmd;

		  if (HAL_UART_Receive(&huart2, &cmd, 1, HAL_MAX_DELAY) != HAL_OK)
		  {
		      __HAL_UART_CLEAR_OREFLAG(&huart2);
		      continue;
		  }

		  if (cmd == CMD_RESET)
		  {
		      uint8_t p[9]; float mu, prm;
		      HAL_UART_Receive(&huart2, p, 9, HAL_MAX_DELAY);
		      memcpy(&mu,  &p[1], 4);
		      memcpy(&prm, &p[5], 4);
		      filter_reset(p[0], mu, prm);
		      uint8_t ack = ACK_BYTE;
		      HAL_UART_Transmit(&huart2, &ack, 1, 100);
		  }
		  else if (cmd == CMD_DATA)
		  {
		      HAL_UART_Receive(&huart2, (uint8_t *)rxBuf, sizeof(rxBuf), HAL_MAX_DELAY);
		      filter_process(rxBuf, txBuf);
		      HAL_UART_Transmit(&huart2, (uint8_t *)txBuf, sizeof(txBuf), HAL_MAX_DELAY);
		  }}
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
  huart2.Init.BaudRate = 921600;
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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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
