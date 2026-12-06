/*
 * SCPI_Calibration.c
 *
 *  Created on: Apr 21, 2024
 *      Author: grzegorz
 */

// --------------------------------------------------------------------------------------------------------------------

#include "math.h"

#include "scpi_calibration.h"
#include "bsp.h"
#include "EEPROM.h"

// --------------------------------------------------------------------------------------------------------------------

extern bsp_t bsp;

// --------------------------------------------------------------------------------------------------------------------

#define ADC_ID                      1
#define DAC_ID                      2
#define ADC_CALIB_OFFSET            1
#define ADC_CALIB_OFFSET_LINEARITY  2

#define CAL_LIMIT_HIGH  1.1f
#define CAL_LIMIT_LOW 0.9f
#define CAL_SAMP_COUNT  1000


// --------------------------------------------------------------------------------------------------------------------

int8_t adc_calib_done = 0;
int8_t dac_calib_done = 0;

scpi_choice_def_t adc_calib_count[] =
{
    { "ADC", ADC_ID },
    { "DAC", DAC_ID },
    SCPI_CHOICE_LIST_END
};

// --------------------------------------------------------------------------------------------------------------------

scpi_result_t SCPI_CalibrationCountQ(scpi_t * context)
{
  int32_t value = 0;

  if (!SCPI_ParamChoice(context, adc_calib_count, &value, TRUE))
  {
    return SCPI_RES_ERR;
  }

  if(ADC_ID == value)
  {
    SCPI_ResultUInt32(context, bsp.eeprom.structure.calib_adc.count);
  }
  else if (DAC_ID == value)
  {
    SCPI_ResultUInt32(context, bsp.eeprom.structure.calib_dac.count);
  }
  else
  {
    SCPI_ErrorPush(context, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    return SCPI_RES_ERR;
  }

	return SCPI_RES_OK;
}


// --------------------------------------------------------------------------------------------------------------------

scpi_result_t SCPI_CalibrationStore(scpi_t * context)
{

  int32_t value;

	if (bsp.security.status)
	{
		SCPI_ErrorPush(context, SCPI_ERROR_CALIBRATION_MEMORY_SECURE);
		return SCPI_RES_ERR;
	}

  if (!SCPI_ParamChoice(context, adc_calib_count, &value, TRUE))
  {
    return SCPI_RES_ERR;
  }

  if(ADC_ID == value)
  {
    bsp.eeprom.structure.calib_adc.count += 1;
  }
  else if (DAC_ID == value)
  {
    bsp.eeprom.structure.calib_dac.count += 1;
  }
  else
  {
    SCPI_ErrorPush(context, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    return SCPI_RES_ERR;
  }


	if (BSP_OK != EEPROM_Write(&bsp.eeprom, EEPROM_CFG_SIZE))
	{
		SCPI_ErrorPush(context, SCPI_ERROR_SYSTEM_ERROR);
		return SCPI_RES_ERR;
	}



	return SCPI_RES_OK;
}


// --------------------------------------------------------------------------------------------------------------------

scpi_result_t SCPI_CalibrationValue(scpi_t * context)
{
  return SCPI_RES_OK;
}


// --------------------------------------------------------------------------------------------------------------------

scpi_result_t SCPI_CalibrationValueQ(scpi_t * context)
{
	double calib_val[2] = {0.0, 0.0};
  int32_t value = 0;



  if (!SCPI_ParamChoice(context, adc_calib_count, &value, TRUE))
  {
    return SCPI_RES_ERR;
  }

  if(ADC_ID == value)
  {
    calib_val[0] = bsp.eeprom.structure.calib_adc.gain;
    calib_val[1] = bsp.eeprom.structure.calib_adc.offset;
  }
  else if (DAC_ID == value)
  {
    calib_val[0] = bsp.eeprom.structure.calib_dac.gain;
    calib_val[1] = bsp.eeprom.structure.calib_dac.offset;
  }
  else
  {
    SCPI_ErrorPush(context, SCPI_ERROR_ILLEGAL_PARAMETER_VALUE);
    return SCPI_RES_ERR;
  }

  SCPI_ResultArrayDouble(context, calib_val, 2, SCPI_FORMAT_NORMAL);
	return SCPI_RES_OK;
}


// --------------------------------------------------------------------------------------------------------------------


scpi_result_t SCPI_CalibrationAdcAutoMode(scpi_t * context)
{
  return SCPI_RES_OK;
}
