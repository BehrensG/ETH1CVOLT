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
#include "app_azure_rtos.h"

bsp_t bsp;

#define INA159A_MID (double)2.5
#define INA159A_GAIN (double)5.0
#define MAX5719_MID (double)2.5

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi3;

#define SAMPLE_COUNT 10

TX_EVENT_FLAGS_GROUP bsp_event_ptr;
TX_THREAD bsp_measure_thread;

__attribute__((aligned(4)))        int8_t bsp_measure_thread_stack[512];

void bsp_measure_thread_entry(ULONG thread_input) {
  TX_THREAD_NOT_USED(thread_input);

  static uint32_t meas_count = 0;
  uint32_t flag_value = 0;
  double tmp_meas = 0.0;
  double sum = 0.0;
  double avrg = 0.0;

  while (1) {
    tx_thread_sleep(20);

    tx_event_flags_get(&bsp_event_ptr, FLAG_VOLT_CHANGE, TX_OR_CLEAR,
                       &flag_value, TX_NO_WAIT);
    if (flag_value & FLAG_VOLT_CHANGE) {
      meas_count = 0;
      sum = 0.0;

    }

    bsp_read_voltage(&tmp_meas);
    sum += tmp_meas;
    meas_count++;

    if (meas_count == SAMPLE_COUNT) {
      avrg = sum / meas_count;
      bsp.meas = avrg;
      meas_count = 0;
      sum = 0.0;
      tx_event_flags_set(&bsp_event_ptr, FLAG_MEAS_DONE, TX_OR);
    }
  }
}

void bsp_init_threads(void) {
  tx_event_flags_create(&bsp_event_ptr, "BSP Event Flag");

  tx_thread_create(&bsp_measure_thread, "BSP Measurement Thread",
                   bsp_measure_thread_entry, 0, bsp_measure_thread_stack, 512,
                   10, 1, TX_NO_TIME_SLICE, TX_AUTO_START);

}

void bsp_init_data(void) {
  bsp.range = 10;
  bsp.ltc2400_auto_calib.gain = 1.00163363178079886697;
  bsp.ltc2400_auto_calib.offset = -0.00819 / 2;
  bsp.meas = 0.0;
}

void bsp_init(void) {
  bsp_init_data();
  max5719_init();  // This should be always first. To set the output voltage to 0V for MAX5719_BIPOLAR mode.
  dg412_init();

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
  double sum = 0.0;
  double avrg = 0.0;

  ltc2400_read_voltage(&hspi1, &v_read);

#if defined(MAX5719_BIPOLAR)

  v_read = (v_read - INA159A_MID ) * INA159A_GAIN;

  if (10 == bsp.range) {
    *voltage = v_read;
  } else {
    *voltage = v_read * (double) 2.0;
  }

#elif defined(MAX5719_UNIPOLAR)

	avrg = bsp.ltc2400_auto_calib.gain * avrg + bsp.ltc2400_auto_calib.offset;

	if (10 == bsp.range) {
		*voltage = v_read * (double) 2.0;
	} else {
		*voltage = v_read * (double) 4.0;
	}
#endif
  return HAL_OK;

}

HAL_StatusTypeDef bsp_set_voltage(double voltage) {

  HAL_StatusTypeDef hal_status = HAL_OK;
  double mdac_voltage = 0.0;

#if defined(MAX5719_BIPOLAR)

  if (10 == bsp.range) {
    mdac_voltage = MAX5719_MID + voltage / 4;
  } else {
    mdac_voltage = MAX5719_MID + voltage / 8;
  }

#elif defined(MAX5719_UNIPOLAR)

	if (10 == bsp.range)
	{
		mdac_voltage = voltage / 2;
	}
	else
	{
		mdac_voltage = voltage / 4;
	}

#endif

  hal_status = max5719_set_voltage(&hspi3, mdac_voltage);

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

