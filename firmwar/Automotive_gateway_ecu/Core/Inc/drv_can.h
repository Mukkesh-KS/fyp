#ifndef DRV_CAN_H
#define DRV_CAN_H

#include "main.h"
#include <stdint.h>

HAL_StatusTypeDef DRV_CAN_Init(void);

HAL_StatusTypeDef DRV_CAN_Transmit(uint32_t id,
                                  uint8_t *data,
                                   uint8_t length);

HAL_StatusTypeDef DRV_CAN_Receive(CAN_RxHeaderTypeDef *header,
                                  uint8_t *data,
                                  uint32_t timeout_ms);

#endif /* DRV_CAN_H */
