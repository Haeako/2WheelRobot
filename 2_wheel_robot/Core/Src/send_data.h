/*
 * send_data.h
 *
 *  Created on: Dec 10, 2025
 *      Author: LENOVO
 */

#ifndef SRC_SEND_DATA_H_
#define SRC_SEND_DATA_H_

#include  "stm32f4xx_hal.h"
#define BL_BUFFER_LEN  1

uint8_t *RxData;
char RxBuffer[BL_BUFFER_LEN] = {0};
char TxBuffer[BL_BUFFER_LEN] = {0};

extern UART_HandleTypeDef huart1;
// TOdo : Doc lay gia tri TU HC-05

#endif /* SRC_SEND_DATA_H_ */
