/* ============================================================
 * NLMS adaptive noise canceller - STM32F446RE (NUCLEO-F446RE)
 * Paste each block into the matching USER CODE section of the
 * main.c that CubeMX/CubeIDE generates.
 * Protocol (USART2 @ 921600, ST-LINK virtual COM port):
 *   PC -> MCU : 0xA6 + float32 mu (LE)          -> MCU replies 0x06
 *   PC -> MCU : 0xA5 + FRAME*(int16 d, int16 x) -> MCU replies FRAME*int16 (cleaned)
 *   d = contact mic (voice + buzz), x = reference mic (buzz only)
 * ============================================================ */

/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdint.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define FILTER_LEN  32          /* same as MATLAB FilterLength */
#define EPS         1e-8f       /* same as MATLAB epsilon      */
#define FRAME       256         /* samples per UART frame      */
#define CMD_DATA    0xA5
#define CMD_RESET   0xA6
#define ACK_BYTE    0x06
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static float   W[FILTER_LEN];
static float   X[FILTER_LEN];
static float   g_mu = 0.01f;
static int16_t rxBuf[2 * FRAME];   /* interleaved: d0,x0,d1,x1,... */
static int16_t txBuf[FRAME];
/* USER CODE END PV */

/* USER CODE BEGIN 0 */
static void nlms_reset(float mu)
{
    memset(W, 0, sizeof(W));
    memset(X, 0, sizeof(X));
    g_mu = mu;
}

static void nlms_process(const int16_t *in, int16_t *out)
{
    for (int n = 0; n < FRAME; n++)
    {
        float d = in[2 * n]     * (1.0f / 32768.0f);   /* contact mic   */
        float x = in[2 * n + 1] * (1.0f / 32768.0f);   /* reference mic */

        /* shift reference buffer, insert new sample */
        for (int k = FILTER_LEN - 1; k > 0; k--) X[k] = X[k - 1];
        X[0] = x;

        /* filter output (estimated noise) and input power */
        float y = 0.0f, p = 0.0f;
        for (int k = 0; k < FILTER_LEN; k++)
        {
            y += W[k] * X[k];
            p += X[k] * X[k];
        }

        /* error = cleaned signal */
        float e = d - y;

        /* NLMS update */
        float g = g_mu * e / (p + EPS);
        for (int k = 0; k < FILTER_LEN; k++) W[k] += g * X[k];

        /* back to int16 with clipping */
        float o = e * 32768.0f;
        if (o >  32767.0f) o =  32767.0f;
        if (o < -32768.0f) o = -32768.0f;
        out[n] = (int16_t)o;
    }
}
/* USER CODE END 0 */

/* USER CODE BEGIN 2 */
nlms_reset(0.01f);
/* USER CODE END 2 */

/* Inside while (1) { ... } */
/* USER CODE BEGIN 3 */
{
    uint8_t cmd;

    if (HAL_UART_Receive(&huart2, &cmd, 1, HAL_MAX_DELAY) != HAL_OK)
    {
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        continue;
    }

    if (cmd == CMD_RESET)
    {
        float mu;
        HAL_UART_Receive(&huart2, (uint8_t *)&mu, 4, HAL_MAX_DELAY);
        nlms_reset(mu);
        uint8_t ack = ACK_BYTE;
        HAL_UART_Transmit(&huart2, &ack, 1, 100);
    }
    else if (cmd == CMD_DATA)
    {
        HAL_UART_Receive(&huart2, (uint8_t *)rxBuf, sizeof(rxBuf), HAL_MAX_DELAY);
        nlms_process(rxBuf, txBuf);
        HAL_UART_Transmit(&huart2, (uint8_t *)txBuf, sizeof(txBuf), HAL_MAX_DELAY);
    }
}
/* USER CODE END 3 */
