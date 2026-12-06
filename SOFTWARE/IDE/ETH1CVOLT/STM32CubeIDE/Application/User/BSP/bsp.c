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
#include "scpi_def.h"
#include "EEPROM.h"

// --------------------------------------------------------------------------------------------------------------------

bsp_t bsp;
bsp_eeprom_t eeprom_default;

// --------------------------------------------------------------------------------------------------------------------

#define INA159A_MID (double)2.5
#define INA159A_GAIN (double)5.0
#define MAX5719_MID (double)2.5
#define SAMPLE_COUNT 10

// --------------------------------------------------------------------------------------------------------------------
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi3;

TX_EVENT_FLAGS_GROUP bsp_event_ptr;
TX_THREAD bsp_measure_thread;

__attribute__((aligned(4)))         int8_t bsp_measure_thread_stack[512];

// --------------------------------------------------------------------------------------------------------------------

void bsp_init_default_eeprom()
{
  if (bsp.default_cfg)
  {
    bsp.eeprom.structure.ip4_static.gateway[0] = GATEWAY_ADDRESS_0;
    bsp.eeprom.structure.ip4_static.gateway[1] = GATEWAY_ADDRESS_1;
    bsp.eeprom.structure.ip4_static.gateway[2] = GATEWAY_ADDRESS_2;
    bsp.eeprom.structure.ip4_static.gateway[3] = GATEWAY_ADDRESS_3;

    bsp.eeprom.structure.ip4_static.ip[0] = IP_ADDRESS_0;
    bsp.eeprom.structure.ip4_static.ip[1] = IP_ADDRESS_1;
    bsp.eeprom.structure.ip4_static.ip[2] = IP_ADDRESS_2;
    bsp.eeprom.structure.ip4_static.ip[3] = IP_ADDRESS_3;

    bsp.eeprom.structure.ip4_static.netmask[0] = NETMASK_ADDRESS_0;
    bsp.eeprom.structure.ip4_static.netmask[1] = NETMASK_ADDRESS_1;
    bsp.eeprom.structure.ip4_static.netmask[2] = NETMASK_ADDRESS_2;
    bsp.eeprom.structure.ip4_static.netmask[3] = NETMASK_ADDRESS_3;
  } else
  {
    bsp.eeprom.structure.ip4_static.gateway[0] = GATEWAY_ADDRESS_0;
    bsp.eeprom.structure.ip4_static.gateway[1] = GATEWAY_ADDRESS_1;
    bsp.eeprom.structure.ip4_static.gateway[2] = GATEWAY_ADDRESS_2;
    bsp.eeprom.structure.ip4_static.gateway[3] = GATEWAY_ADDRESS_3;

    bsp.eeprom.structure.ip4_static.ip[0] = IP_ADDRESS_0;
    bsp.eeprom.structure.ip4_static.ip[1] = IP_ADDRESS_1;
    bsp.eeprom.structure.ip4_static.ip[2] = IP_ADDRESS_2;
    bsp.eeprom.structure.ip4_static.ip[3] = IP_ADDRESS_3;

    bsp.eeprom.structure.ip4_static.netmask[0] = NETMASK_ADDRESS_0;
    bsp.eeprom.structure.ip4_static.netmask[1] = NETMASK_ADDRESS_1;
    bsp.eeprom.structure.ip4_static.netmask[2] = NETMASK_ADDRESS_2;
    bsp.eeprom.structure.ip4_static.netmask[3] = NETMASK_ADDRESS_3;

    bsp.eeprom.structure.ip4_static.MAC[0] = MAC_0;
    bsp.eeprom.structure.ip4_static.MAC[1] = MAC_1;
    bsp.eeprom.structure.ip4_static.MAC[2] = MAC_2;
    bsp.eeprom.structure.ip4_static.MAC[3] = MAC_3;
    bsp.eeprom.structure.ip4_static.MAC[4] = MAC_4;
    bsp.eeprom.structure.ip4_static.MAC[5] = MAC_5;

    bsp.eeprom.structure.calib_adc.gain = (double) 1.0;
    bsp.eeprom.structure.calib_dac.gain = (double) 1.0;
    bsp.eeprom.structure.calib_adc.offset = (double) 0.0;
    bsp.eeprom.structure.calib_dac.offset = (double) 0.0;
    bsp.eeprom.structure.calib_adc.count = (uint32_t) 0;
    bsp.eeprom.structure.calib_dac.count = (uint32_t) 0;

    bsp.eeprom.structure.services.mdns = (uint8_t) 1;

    strncpy(bsp.eeprom.structure.info.serial_number, SCPI_IDN3, STRING_LENGTH);

    eeprom_default = bsp.eeprom;
  }

}

static void bsp_init_ip4_current()
{
  if (bsp.default_cfg)
  {
    bsp.ip4_current.MAC[0] = bsp.eeprom.structure.ip4_static.MAC[0];
    bsp.ip4_current.MAC[1] = bsp.eeprom.structure.ip4_static.MAC[1];
    bsp.ip4_current.MAC[2] = bsp.eeprom.structure.ip4_static.MAC[2];
    bsp.ip4_current.MAC[3] = bsp.eeprom.structure.ip4_static.MAC[3];
    bsp.ip4_current.MAC[4] = bsp.eeprom.structure.ip4_static.MAC[4];
    bsp.ip4_current.MAC[5] = bsp.eeprom.structure.ip4_static.MAC[5];

    bsp.ip4_current.gateway[0] = GATEWAY_ADDRESS_0;
    bsp.ip4_current.gateway[1] = GATEWAY_ADDRESS_1;
    bsp.ip4_current.gateway[2] = GATEWAY_ADDRESS_2;
    bsp.ip4_current.gateway[3] = GATEWAY_ADDRESS_3;

    bsp.ip4_current.ip[0] = IP_ADDRESS_0;
    bsp.ip4_current.ip[1] = IP_ADDRESS_1;
    bsp.ip4_current.ip[2] = IP_ADDRESS_2;
    bsp.ip4_current.ip[3] = IP_ADDRESS_3;

    bsp.ip4_current.netmask[0] = NETMASK_ADDRESS_0;
    bsp.ip4_current.netmask[1] = NETMASK_ADDRESS_1;
    bsp.ip4_current.netmask[2] = NETMASK_ADDRESS_2;
    bsp.ip4_current.netmask[3] = NETMASK_ADDRESS_3;
  } else
  {
    bsp.ip4_current.MAC[0] = bsp.eeprom.structure.ip4_static.MAC[0];
    bsp.ip4_current.MAC[1] = bsp.eeprom.structure.ip4_static.MAC[1];
    bsp.ip4_current.MAC[2] = bsp.eeprom.structure.ip4_static.MAC[2];
    bsp.ip4_current.MAC[3] = bsp.eeprom.structure.ip4_static.MAC[3];
    bsp.ip4_current.MAC[4] = bsp.eeprom.structure.ip4_static.MAC[4];
    bsp.ip4_current.MAC[5] = bsp.eeprom.structure.ip4_static.MAC[5];

    bsp.ip4_current.gateway[0] = bsp.eeprom.structure.ip4_static.gateway[0];
    bsp.ip4_current.gateway[1] = bsp.eeprom.structure.ip4_static.gateway[1];
    bsp.ip4_current.gateway[2] = bsp.eeprom.structure.ip4_static.gateway[2];
    bsp.ip4_current.gateway[3] = bsp.eeprom.structure.ip4_static.gateway[3];

    bsp.ip4_current.ip[0] = bsp.eeprom.structure.ip4_static.ip[0];
    bsp.ip4_current.ip[1] = bsp.eeprom.structure.ip4_static.ip[1];
    bsp.ip4_current.ip[2] = bsp.eeprom.structure.ip4_static.ip[2];
    bsp.ip4_current.ip[3] = bsp.eeprom.structure.ip4_static.ip[3];

    bsp.ip4_current.netmask[0] = bsp.eeprom.structure.ip4_static.netmask[0];
    bsp.ip4_current.netmask[1] = bsp.eeprom.structure.ip4_static.netmask[1];
    bsp.ip4_current.netmask[2] = bsp.eeprom.structure.ip4_static.netmask[2];
    bsp.ip4_current.netmask[3] = bsp.eeprom.structure.ip4_static.netmask[3];
  }

}

void bps_eeprom_init()
{

  bsp_result_t status;

  if (!LL_GPIO_IsInputPinSet(MCU_DEF_GPIO_Port, MCU_DEF_Pin))
  {
    bsp.default_cfg = true;

  } else
  {
    bsp.default_cfg = false;
  }

  status = EEPROM_Status();

  switch (status)
  {
    case BSP_EEPROM_EMPTY: {
      bsp_init_default_eeprom();
      status = EEPROM_Write(&bsp.eeprom, EEPROM_CFG_SIZE);
      status = EEPROM_Read(&bsp.eeprom, EEPROM_CFG_SIZE);
      if (BSP_OK == status)
      {
        bsp_init_ip4_current();
      };
      break;
    }
    case BSP_OK: {
      status = EEPROM_Read(&bsp.eeprom, EEPROM_CFG_SIZE);
      if (BSP_OK == status)
      {
        bsp_init_ip4_current();
      };
      break;
    }
    default: {
      bsp.default_cfg = true;
      bsp_init_default_eeprom();
      bsp_init_ip4_current();

    }
      ;
      break;
  }

}

void bsp_measure_thread_entry(ULONG thread_input)
{
  TX_THREAD_NOT_USED(thread_input);

  static uint32_t meas_count = 0;
  uint32_t flag_value = 0;
  double tmp_meas = 0.0;
  double sum = 0.0;
  double avrg = 0.0;

  while (1)
  {
    tx_thread_sleep(20);

    tx_event_flags_get(&bsp_event_ptr, FLAG_VOLT_CHANGE, TX_OR_CLEAR,
                       &flag_value, TX_NO_WAIT);
    if (flag_value & FLAG_VOLT_CHANGE)
    {
      meas_count = 0;
      sum = 0.0;

    }

    bsp_read_voltage(&tmp_meas);
    sum += tmp_meas;
    meas_count++;

    if (meas_count == SAMPLE_COUNT)
    {
      avrg = sum / meas_count;
      bsp.meas = avrg;
      meas_count = 0;
      sum = 0.0;
      tx_event_flags_set(&bsp_event_ptr, FLAG_MEAS_DONE, TX_OR);
    }
  }
}

void bsp_init_threads(void)
{
  tx_event_flags_create(&bsp_event_ptr, "BSP Event Flag");

  tx_thread_create(&bsp_measure_thread, "BSP Measurement Thread",
                   bsp_measure_thread_entry, 0, bsp_measure_thread_stack, 512,
                   10, 1, TX_NO_TIME_SLICE, TX_AUTO_START);

}

void bsp_init_data(void)
{
  bsp.range = 10;
  bsp.ltc2400_auto_calib.gain = 1.00163363178079886697;
  bsp.ltc2400_auto_calib.offset = -0.00819 / 2;
  bsp.meas = 0.0;
}

void bsp_init(void)
{

  bsp_init_data();
  bps_eeprom_init();
  max5719_init();  // This should be always first. To set the output voltage to 0V for MAX5719_BIPOLAR mode.
  dg412_init();

  HAL_Delay(20);
  LL_GPIO_SetOutputPin(MCU_REL_RESET_GPIO_Port, MCU_REL_RESET_Pin);
  HAL_Delay(20);
  LL_GPIO_ResetOutputPin(MCU_REL_RESET_GPIO_Port, MCU_REL_RESET_Pin);
  LL_GPIO_SetOutputPin(MCU_ADC_NSS_GPIO_Port, MCU_ADC_NSS_Pin);
  //bsp_auto_calib();

}

HAL_StatusTypeDef bsp_read_voltage(double *voltage)
{
  HAL_StatusTypeDef hal_status = HAL_OK;
  double v_read = 0.0;

  hal_status = ltc2400_read_voltage(&hspi1, &v_read);

#if defined(MAX5719_BIPOLAR)

  v_read = (v_read - INA159A_MID ) * INA159A_GAIN;

  if (10 == bsp.range)
  {
    *voltage = v_read;
  } else
  {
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

HAL_StatusTypeDef bsp_set_voltage(double voltage)
{

  HAL_StatusTypeDef hal_status = HAL_OK;
  double mdac_voltage = 0.0;

#if defined(MAX5719_BIPOLAR)

  if (10 == bsp.range)
  {
    mdac_voltage = MAX5719_MID + voltage / 4;
  } else
  {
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

HAL_StatusTypeDef bsp_auto_calib()
{

  double meas = 0.0;
  double sum = 0.0;
  double offset = 0.0;
  double gain = 0.0;

  dg412_vref();

  for (uint8_t i = 0; i < SAMPLE_COUNT; i++)
  {
    ltc2400_read_voltage(&hspi1, &meas);
    sum += meas;
  }
  gain = sum / (double) SAMPLE_COUNT;
  bsp.ltc2400_auto_calib.gain = V_REF / gain;

  sum = 0.0;

  dg412_gnd();

  for (uint8_t i = 0; i < SAMPLE_COUNT; i++)
  {
    ltc2400_read_voltage(&hspi1, &meas);
    sum += meas;
  }
  offset = sum / (double) SAMPLE_COUNT;

  bsp.ltc2400_auto_calib.offset = (double) (-1) * offset;

  dg412_meas();

  return HAL_OK;

}

