/*
 * LTC2400.c
 *
 *  Created on: Nov 10, 2026
 *      Author: grzegorz
 */

#include "ltc2400.h"
#include "dg412.h"
#include "bsp.h"


extern bsp_t bsp;

HAL_StatusTypeDef ltc2400_read_voltage(SPI_HandleTypeDef *hspi, double *voltage) {

	double adc_voltage = 0.0;
	HAL_StatusTypeDef hal_status;
	uint32_t timeout = 0;
	uint8_t rx_buf[4] = { 0, 0, 0, 0 };
	uint32_t raw_adc = 0;


	LL_GPIO_ResetOutputPin(MCU_ADC_NSS_GPIO_Port, MCU_ADC_NSS_Pin);
	hal_status = HAL_SPI_Receive(hspi, rx_buf, 4, 2000);
	LL_GPIO_SetOutputPin(MCU_ADC_NSS_GPIO_Port, MCU_ADC_NSS_Pin);

	HAL_Delay(180);

	LL_GPIO_ResetOutputPin(MCU_ADC_NSS_GPIO_Port, MCU_ADC_NSS_Pin);
	hal_status = HAL_SPI_Receive(hspi, rx_buf, 4, 2000);
	LL_GPIO_SetOutputPin(MCU_ADC_NSS_GPIO_Port, MCU_ADC_NSS_Pin);

	raw_adc = ((uint32_t) rx_buf[3] << 24) | ((uint32_t) rx_buf[2] << 16)
			| ((uint32_t) rx_buf[1] << 8) | ((uint32_t) rx_buf[0]);

	raw_adc = (raw_adc >> 4) & 0x00FFFFFF;

#if defined(MAX5719_UNIPOLAR)

	adc_voltage = (double)raw_adc * LTC2400_LSB;
	*voltage = adc_voltage;

#elif defined(MAX5719_BIPOLAR)
#endif

	return hal_status;
}


