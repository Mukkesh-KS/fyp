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
#include "i2s.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdint.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * Real-time electrolarynx prototype (Nucleo-F446RE)
 *   mic1 (PA0) = contact mic   = d (primary)
 *   mic2 (PA1) = reference mic = x
 *   ADC1 (TIM3 trigger 16 kHz, DMA) -> filter -> I2S2 (DMA) -> MAX98357A
 *
 * Blue button B1 cycles modes:
 *   0 = fixed 120 Hz buzz (test amp + transducer, no mic)
 *   1 = mic1 pass-through
 *   2 = NLMS + double-talk detector
 *   3 = RLS
 *   4 = buzz gated by mic1 level
 */
#define FS_HZ          16000.0f
#define BLOCK          32                 /* frames per block (2 ms)           */
#define ADC_LEN        512                /* half-words: 256 frames x 2 mics   */
#define I2S_LEN        (BLOCK * 2 * 2)    /* 2 blocks x BLOCK frames x L/R     */
#define NUM_MODES      5

#define NLMS_LEN       128
#define RLS_LEN        16
#define EPS            1e-8f
#define RLS_DELTA_INV  100.0f
#define NLMS_AF        0.01f
#define NLMS_DRIFT     1.0003f
#define NLMS_MU_LO     0.0005f

#define MIC_GAIN       16.0f              /* software gain on both mics        */
#define OUT_VOL        0.25f              /* keep LOW for first tests          */
#define F0_HZ          120.0f
#define BUZZ_THRESH    0.05f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static float   Wn[NLMS_LEN], Xn[NLMS_LEN];
static float   Wr[RLS_LEN],  Xr[RLS_LEN], P[RLS_LEN][RLS_LEN];
static float   g_mu = 0.1f, g_thr = 1.5f;
static float   g_lam = 0.9999f, g_inv_lam = 1.0001f;
static float   g_Pe = 1.0f, g_Pf = 1.0f;
static uint8_t g_algo = 0;                 /* 0 = NLMS+DTD, 1 = RLS */

static uint16_t adc_buf[ADC_LEN];          /* interleaved mic1, mic2 */
static int16_t  i2s_buf[I2S_LEN];
static volatile int8_t  blk_ready = -1;
static volatile uint8_t mode = 0;

static float dc1_x, dc1_y, dc2_x, dc2_y;
static float phase, env, buzz_amp;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static inline float dc_block(float x, float *xp, float *yp)
{
    float y = x - *xp + 0.995f * *yp;
    *xp = x; *yp = y;
    return y;
}

static void filter_reset(uint8_t algo, float mu, float param)
{
    g_algo = algo; g_mu = mu;
    g_thr = param;
    g_lam = param; g_inv_lam = 1.0f / param;
    g_Pe = 1.0f; g_Pf = 1.0f;
    memset(Wn, 0, sizeof(Wn)); memset(Xn, 0, sizeof(Xn));
    memset(Wr, 0, sizeof(Wr)); memset(Xr, 0, sizeof(Xr));
    for (int i = 0; i < RLS_LEN; i++)
        for (int j = 0; j < RLS_LEN; j++)
            P[i][j] = (i == j) ? RLS_DELTA_INV : 0.0f;
}

/* ---- NLMS with double-talk detector ---- */
static float nlms_step(float d, float x)
{
    for (int k = NLMS_LEN - 1; k > 0; k--) Xn[k] = Xn[k - 1];
    Xn[0] = x;
    float y = 0.0f, p = 0.0f;
    for (int k = 0; k < NLMS_LEN; k++) { y += Wn[k] * Xn[k]; p += Xn[k] * Xn[k]; }
    float e = d - y;

    g_Pe = (1.0f - NLMS_AF) * g_Pe + NLMS_AF * e * e;
    if (g_Pe < g_Pf) g_Pf = g_Pe;
    else             g_Pf *= NLMS_DRIFT;

    float mu = (g_Pe < g_thr * g_Pf) ? g_mu : NLMS_MU_LO;
    float g  = mu * e / (p + EPS);
    for (int k = 0; k < NLMS_LEN; k++) Wn[k] += g * Xn[k];
    return e;
}

/* ---- RLS ---- */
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

    for (int i = 0; i < RLS_LEN; i++)
        for (int j = i; j < RLS_LEN; j++)
        {
            float v = (P[i][j] - k[i] * Px[j]) * g_inv_lam;
            P[i][j] = v; P[j][i] = v;
        }
    return e;
}

static inline int16_t to_i16(float s)
{
    s *= OUT_VOL;
    if (s >  1.0f) s =  1.0f;
    if (s < -1.0f) s = -1.0f;
    return (int16_t)(s * 32767.0f);
}

/* Fill half 'h' (0 or 1) of the I2S buffer with one block of output */
static void process_block(int h)
{
    uint32_t left = __HAL_DMA_GET_COUNTER(hadc1.DMA_Handle);
    uint32_t wr   = (ADC_LEN - left) & ~1u;       /* next ADC write position */
    int16_t *out  = &i2s_buf[h * BLOCK * 2];

    for (int i = 0; i < BLOCK; i++)
    {
        uint32_t idx = (wr + ADC_LEN - 2u * (BLOCK - i)) % ADC_LEN;
        float d = dc_block((float)adc_buf[idx]     / 2048.0f, &dc1_x, &dc1_y) * MIC_GAIN;
        float x = dc_block((float)adc_buf[idx + 1] / 2048.0f, &dc2_x, &dc2_y) * MIC_GAIN;

        phase += F0_HZ / FS_HZ;
        if (phase >= 1.0f) phase -= 1.0f;
        float saw = 2.0f * phase - 1.0f;

        float s;
        switch (mode) {
        case 0:  s = saw; break;
        case 1:  s = d;   break;
        case 2:  s = nlms_step(d, x); break;
        case 3:  s = rls_step(d, x);  break;
        default:
            env      += 0.002f * (fabsf(d) - env);
            buzz_amp += 0.01f  * (((env > BUZZ_THRESH) ? 1.0f : 0.0f) - buzz_amp);
            s = saw * buzz_amp;
            break;
        }
        out[2 * i]     = to_i16(s);   /* left  */
        out[2 * i + 1] = to_i16(s);   /* right */
    }
}

void HAL_I2S_TxHalfCpltCallback(I2S_HandleTypeDef *hi2s) { if (hi2s == &hi2s2) blk_ready = 0; }
void HAL_I2S_TxCpltCallback(I2S_HandleTypeDef *hi2s)     { if (hi2s == &hi2s2) blk_ready = 1; }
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
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_I2S2_Init();
  /* USER CODE BEGIN 2 */
  filter_reset(0, 0.1f, 1.5f);
  memset(i2s_buf, 0, sizeof(i2s_buf));
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_LEN);   /* arm ADC first */
  HAL_TIM_Base_Start(&htim3);                                 /* then trigger  */
  HAL_I2S_Transmit_DMA(&hi2s2, (uint16_t *)i2s_buf, I2S_LEN);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    static uint32_t last_press = 0;
    static uint8_t  prev = 1;

    if (blk_ready >= 0) {
        int h = blk_ready;
        blk_ready = -1;
        process_block(h);
    }

    uint8_t now = HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin);   /* low = pressed */
    if (prev == 1 && now == 0 && (HAL_GetTick() - last_press) > 250) {
        last_press = HAL_GetTick();
        mode = (mode + 1) % NUM_MODES;
        if (mode == 2)      filter_reset(0, 0.1f, 1.5f);      /* NLMS + DTD */
        else if (mode == 3) filter_reset(1, 0.0f, 0.9999f);   /* RLS        */
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
    prev = now;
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
