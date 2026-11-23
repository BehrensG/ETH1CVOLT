/*
 * bsp.c
 *
 *  Created on: Nov 8, 2026
 *      Author: grzegorz
 */

#include "bsp.h"
#include "dg412.h"
#include "ltc2400.h"
#include "max5719.h"

bsp_t bsp;

#if BIPOLAR
#define INA159A_MID (double)2.5
#define INA159A_GAIN (double)5.0
#endif

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi3;

#define SAMPLE_COUNT 10


void bsp_init_data(void)
{
	bsp.range = 10;
	bsp.ltc2400_auto_calib.gain = 1.00163363178079886697;
	bsp.ltc2400_auto_calib.offset = -0.00819/2 ;
}

void bsp_init(void) {
	bsp_init_data();
	dg412_init();
	max5719_init();

	HAL_Delay(20);
	LL_GPIO_SetOutputPin(MCU_REL_RESET_GPIO_Port, MCU_REL_RESET_Pin);
	HAL_Delay(20);
	LL_GPIO_ResetOutputPin(MCU_REL_RESET_GPIO_Port, MCU_REL_RESET_Pin);
	LL_GPIO_SetOutputPin(MCU_ADC_NSS_GPIO_Port, MCU_ADC_NSS_Pin);
	//bsp_auto_calib();

}

HAL_StatusTypeDef bsp_read_voltage(double *voltage) {
	HAL_StatusTypeDef hal_status = HAL_OK;
	double v_read = 0.0;
	double sum  = 0.0;
	double avrg = 0.0;

	for (uint16_t i = 0; i < AVERAGE_COUNT; i++)
	{
		ltc2400_read_voltage(&hspi1, &v_read);
		sum += v_read;
	}
	avrg = sum/ AVERAGE_COUNT;

#if defined(MAX5719_BIPOLAR)
		v_read = (v_read - INA159A_MID ) * INA159A_GAIN;
#elif defined(MAX5719_UNIPOLAR)
		avrg = bsp.ltc2400_auto_calib.gain*avrg + bsp.ltc2400_auto_calib.offset;

	if (10 == bsp.range) {
		*voltage = avrg * (double) 2.0;
	} else {
		*voltage = avrg * (double) 4.0;
	}

	return HAL_OK;

}
#endif

HAL_StatusTypeDef bsp_set_voltage( double voltage) {
	HAL_StatusTypeDef hal_status = HAL_OK;

	hal_status = max5719_set_voltage(&hspi3, voltage / 2);

	return hal_status;
}

HAL_StatusTypeDef bsp_auto_calib() {

	double meas = 0.0;
	double sum = 0.0;
	double offset = 0.0;
	double gain = 0.0;

	dg412_vref();

	for (uint8_t i = 0; i < SAMPLE_COUNT; i++) {
		ltc2400_read_voltage(&hspi1, &meas);
		sum += meas;
	}
	gain = sum / (double) SAMPLE_COUNT;
	bsp.ltc2400_auto_calib.gain = V_REF / gain;

	sum = 0.0;

	dg412_gnd();

	for (uint8_t i = 0; i < SAMPLE_COUNT; i++) {
		ltc2400_read_voltage(&hspi1, &meas);
		sum += meas;
	}
	offset = sum / (double) SAMPLE_COUNT;

	bsp.ltc2400_auto_calib.offset = (double) (-1) * offset;

	dg412_meas();

	return HAL_OK;

}

