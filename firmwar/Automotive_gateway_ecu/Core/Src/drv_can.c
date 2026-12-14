#include "drv_can.h"

extern CAN_HandleTypeDef hcan1;

HAL_StatusTypeDef DRV_CAN_Init(void)
{
    return HAL_CAN_Start(&hcan1);
}

HAL_StatusTypeDef DRV_CAN_Transmit(uint32_t id,
                                   uint8_t *data,
                                   uint8_t length)
{
    CAN_TxHeaderTypeDef txHeader = {0};
    uint32_t txMailbox;

    if ((id > 0x7FFU) || (data == NULL) || (length > 8U))
    {
        return HAL_ERROR;
    }

    txHeader.StdId = id;
    txHeader.IDE = CAN_ID_STD;
    txHeader.RTR = CAN_RTR_DATA;
    txHeader.DLC = length;
    txHeader.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(&hcan1, &txHeader,
                                data, &txMailbox);
}

HAL_StatusTypeDef DRV_CAN_Receive(CAN_RxHeaderTypeDef *header,
                                  uint8_t *data,
                                  uint32_t timeout_ms)
{
    uint32_t startTick = HAL_GetTick();

    if ((header == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    while (HAL_CAN_GetRxFifoFillLevel(&hcan1,
                                      CAN_RX_FIFO0) == 0U)
    {
        if ((HAL_GetTick() - startTick) >= timeout_ms)
        {
            return HAL_TIMEOUT;
        }
    }

    return HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0,
                                header, data);
}
