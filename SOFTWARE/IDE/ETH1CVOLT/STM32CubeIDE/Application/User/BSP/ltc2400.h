/*
 * LTC2400.c
 *
 *  Created on: Nov 8, 2026
 *      Author: grzegorz
 */

#ifndef APPLICATION_USER_BSP_LTC2400_C_
#define APPLICATION_USER_BSP_LTC2400_C_

#include "main.h"

#define MAX_TIMEOUT 250
#define V_REF (double)5.0
#define LTC2400_LSB (double)0.00000029802322387695

HAL_StatusTypeDef ltc2400_read_voltage(SPI_HandleTypeDef* hspi, double* voltage);

#endif /* APPLICATION_USER_BSP_LTC2400_C_ */
