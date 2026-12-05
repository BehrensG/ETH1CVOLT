/*-
 * Copyright (c) 2012-2013 Jan Breuer,
 *
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
 * OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * @file   scpi-def.c
 * @date   Thu Nov 15 10:58:45 UTC 2012
 *
 * @brief  SCPI parser test
 *
 *
 */

// ----------------------------------------------------------------------------
//#include <stdio.h>
#include "stdlib.h"
#include "string.h"

#include "main.h"
#include "scpi_def.h"
#include "scpi/scpi.h"
#include "error.h"
#include "printf.h"
#include "bsp.h"
#include "app_azure_rtos.h"

// ----------------------------------------------------------------------------

extern bsp_t bsp;
extern TX_EVENT_FLAGS_GROUP bsp_event_ptr;

// ----------------------------------------------------------------------------

#if defined(MAX5719_BIPOLAR)
#define MAX5719_MID (double)2.5
#endif

// ----------------------------------------------------------------------------

scpi_choice_def_t scpi_boolean_select[] = { { "OFF", 0 }, { "ON", 1 },
    { "0", 0 }, { "1", 1 },
    SCPI_CHOICE_LIST_END };

// ----------------------------------------------------------------------------

static scpi_result_t SCPI_Rst(scpi_t *context) {

  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

static scpi_result_t SCPI_IdnQ(scpi_t *context) {
  int32_t ptr = 0;
  char info[46];
  memset(info, 0, 46);

  for (uint8_t i = 0; i < 4; i++) {
    if (context->idn[i]) {
      if (3 == i) {
        ptr += snprintf(info + ptr, sizeof(info) - ptr, "%s", context->idn[i]);
      } else {
        ptr += snprintf(info + ptr, sizeof(info) - ptr, "%s,", context->idn[i]);
      }

    }
  }

  SCPI_ResultCharacters(context, info, strlen(info));
  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

#define TEX_SIZE	256

scpi_result_t SCPI_SystemErrorQ(scpi_t *context) {
  char text[TEX_SIZE];
  const char *data;
  scpi_error_t error;
  int len;

  SCPI_ErrorPop(context, &error);
  data = SCPI_ErrorTranslate(error.error_code);
  len = snprintf_(text, TEX_SIZE, "%d, %s", error.error_code, data);

  SCPI_ResultCharacters(context, text, len);

  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

scpi_result_t SCPI_TS(scpi_t *context) {
  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

scpi_result_t SCPI_TSQ(scpi_t *context) {

  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

scpi_result_t SCPI_Range(scpi_t *context) {
  int32_t value;

  if (!SCPI_ParamUInt32(context, &value, TRUE)) {
    return SCPI_RES_ERR;
  }

  if (10 == value) {

    HAL_Delay(5);
    LL_GPIO_SetOutputPin(MCU_REL_RESET_GPIO_Port, MCU_REL_RESET_Pin);
    HAL_Delay(5);
    LL_GPIO_ResetOutputPin(MCU_REL_RESET_GPIO_Port, MCU_REL_RESET_Pin);

    bsp.range = value;
    bsp_set_voltage(bsp.voltage);

  } else if (20 == value) {

    HAL_Delay(5);
    LL_GPIO_SetOutputPin(MCU_REL_SET_GPIO_Port, MCU_REL_SET_Pin);
    HAL_Delay(5);
    LL_GPIO_ResetOutputPin(MCU_REL_SET_GPIO_Port, MCU_REL_SET_Pin);

    bsp.range = value;
    bsp_set_voltage(bsp.voltage);

  } else {
    SCPI_ErrorPush(context, SCPI_ERROR_NUMERIC_DATA_NOT_ALLOWED);
    return SCPI_RES_ERR;
  }

  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

scpi_result_t SCPI_RangeQ(scpi_t *context) {
  SCPI_ResultUInt32(context, bsp.range);
  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

scpi_result_t SCPI_Voltage(scpi_t *context) {

  double value;

  if (!SCPI_ParamDouble(context, &value, TRUE)) {
    return SCPI_RES_ERR;
  }

#if defined(MAX5719_BIPOLAR)

  if ((10 == bsp.range) && (value > 10 || value < -10)) {
    SCPI_ErrorPush(context, SCPI_ERROR_NUMERIC_DATA_NOT_ALLOWED);
    return SCPI_RES_ERR;
  } else if ((20 == bsp.range) && (value > 20 || value < -20)) {
    SCPI_ErrorPush(context, SCPI_ERROR_DATA_OUT_OF_RANGE);
    return SCPI_RES_ERR;
  }

#elif defined(MAX5719_UNIPOLAR)

	if ((10 == bsp.range) && (value > 10 || value < 0)) {
		SCPI_ErrorPush(context, SCPI_ERROR_NUMERIC_DATA_NOT_ALLOWED);
		return SCPI_RES_ERR;
	} else if ((20 == bsp.range) && (value > 20 || value < 0)) {
		SCPI_ErrorPush(context, SCPI_ERROR_DATA_OUT_OF_RANGE);
		return SCPI_RES_ERR;
	}

#endif

  bsp.voltage = value;
  bsp_set_voltage(bsp.voltage);

  return SCPI_RES_OK;
}

// ----------------------------------------------------------------------------

scpi_result_t SCPI_VoltageQ(scpi_t *context) {

  double tmp_meas = 0.0;
  double sum = 0.0;
  double avrg = 0.0;

  for (uint8_t i = 0; i < 10; i++) {
    bsp_read_voltage(&tmp_meas);
    sum += tmp_meas;
  }
  avrg = sum / 10;
  bsp.meas = avrg;

  SCPI_ResultDouble(context, bsp.meas);

  return SCPI_RES_OK;

}

// ----------------------------------------------------------------------------

const scpi_command_t scpi_commands[] = {
/* IEEE Mandated Commands (SCPI std V1999.0 4.1.1) */
{ .pattern = "*CLS", .callback = SCPI_CoreCls, }, { .pattern = "*ESE",
    .callback = SCPI_CoreEse, },
    { .pattern = "*ESE?", .callback = SCPI_CoreEseQ, }, { .pattern = "*ESR?",
        .callback = SCPI_CoreEsrQ, }, { .pattern = "*IDN?", .callback =
        SCPI_IdnQ, }, { .pattern = "*OPC", .callback = SCPI_CoreOpc, }, {
        .pattern = "*OPC?", .callback = SCPI_CoreOpcQ, }, { .pattern = "*RST",
        .callback = SCPI_Rst, },
    { .pattern = "*SRE", .callback = SCPI_CoreSre, }, { .pattern = "*SRE?",
        .callback = SCPI_CoreSreQ, }, { .pattern = "*STB?", .callback =
        SCPI_CoreStbQ, }, { .pattern = "*TST?", .callback = SCPI_CoreTstQ, }, {
        .pattern = "*WAI", .callback = SCPI_CoreWai, },

    { .pattern = "STATus:QUEStionable[:EVENt]?", .callback =
        SCPI_StatusQuestionableEventQ, },
    /* {.pattern = "STATus:QUEStionable:CONDition?", .callback = scpi_stub_callback,}, */
    { .pattern = "STATus:QUEStionable:ENABle", .callback =
        SCPI_StatusQuestionableEnable, }, { .pattern =
        "STATus:QUEStionable:ENABle?", .callback =
        SCPI_StatusQuestionableEnableQ, },

    { .pattern = "STATus:PRESet", .callback = SCPI_StatusPreset, },

    /* Required SCPI commands (SCPI std V1999.0 4.2.1) */
    { .pattern = "SYSTem:ERRor[:NEXT]?", .callback = SCPI_SystemErrorQ, }, {
        .pattern = "SYSTem:ERRor:COUNt?", .callback = SCPI_SystemErrorCountQ, },
    { .pattern = "SYSTem:VERSion?", .callback = SCPI_SystemVersionQ, },
    /*
     {.pattern = "SYSTem:COMMunicate:LAN:IPADdress", .callback = SCPI_SystemCommunicateLanIpAddress,},
     {.pattern = "SYSTem:COMMunicate:LAN:IPADdress?", .callback = SCPI_SystemCommunicateLanIpAddressQ,},
     {.pattern = "SYSTem:COMMunicate:LAN:SMASk", .callback = SCPI_SystemCommunicateLanIpSmask,},
     {.pattern = "SYSTem:COMMunicate:LAN:SMASk?", .callback = SCPI_SystemCommunicateLanIpSmaskQ,},
     {.pattern = "SYSTem:COMMunicate:LAN:GATEway", .callback = SCPI_SystemCommunicateLanGateway,},
     {.pattern = "SYSTem:COMMunicate:LAN:GATEway?", .callback = SCPI_SystemCommunicateLanGatewayQ,},
     {.pattern = "SYSTem:COMMunicate:LAN:MAC", .callback = SCPI_SystemCommunicateLanMac,},
     {.pattern = "SYSTem:COMMunicate:LAN:MAC?", .callback = SCPI_SystemCommunicateLanMacQ,},
     {.pattern = "SYSTem:COMMunicate:LAN:UPDate", .callback = SCPI_SystemCommunicationLanUpdate,},
     {.pattern = "SYSTem:SECure:STATe", .callback = SCPI_SystemSecureState,},
     {.pattern = "SYSTem:SECure:STATe?", .callback = SCPI_SystemSecureStateQ,},
     {.pattern = "SYSTem:SERVice:MDNS[:ENAble]", .callback = SCPI_SystemServiceMDNSEnable,},
     {.pattern = "SYSTem:SERVice:MDNS[:ENAble]?", .callback = SCPI_SystemServiceMDNSEnableQ,},
     {.pattern = "SYSTem:SERVice:EEPROM", .callback = SCPI_SystemServiceEeprom,},
     {.pattern = "SYSTem:SERVice:RESET", .callback = SCPI_SystemServiceReset,},

     //{.pattern = "TS", .callback = SCPI_TS,},

     {.pattern = "CALibration:COUNt?", .callback = SCPI_CalibrationCountQ,},
     {.pattern = "CALibration:STORe", .callback = SCPI_CalibrationStore,},
     {.pattern = "CALibration:VALue", .callback = SCPI_CalibrationValue,},
     {.pattern = "CALibration:VALue?", .callback = SCPI_CalibrationValueQ,},
     {.pattern = "CALIBration:ADC:AUTO[:MODE]", .callback = SCPI_CalibrationAdcAutoMode,},

     */
    { .pattern = "RANGe", .callback = SCPI_Range, }, { .pattern = "RANGe?",
        .callback = SCPI_RangeQ, }, { .pattern = "VOLTage", .callback =
        SCPI_Voltage, }, { .pattern = "VOLTage?", .callback = SCPI_VoltageQ, },
    { .pattern = "TS", .callback = SCPI_TS, }, { .pattern = "TS?", .callback =
        SCPI_TSQ, },

    SCPI_CMD_LIST_END };

// --------------------------------------------------------------------------------------------------------------------

scpi_interface_t scpi_interface = { .error = SCPI_Error, .write = SCPI_Write,
    .control = SCPI_Control, .flush = SCPI_Flush, .reset = SCPI_Reset, };

// --------------------------------------------------------------------------------------------------------------------

scpi_interface_t scpi_hislip_interface = { .error = SCPI_Error, .write =
    SCPI_WriteHiSLIP, .control = SCPI_Control, .flush = SCPI_Flush, .reset =
    SCPI_Reset, };

scpi_interface_t scpi_vxi11_interface = { .error = SCPI_Error, .write =
    SCPI_VXI11_Write, .control = SCPI_Control, .flush = SCPI_Flush, .reset =
    SCPI_Reset, };

// --------------------------------------------------------------------------------------------------------------------

char scpi_hislip_input_buffer[SCPI_INPUT_BUFFER_LENGTH];
char scpi_input_buffer[SCPI_INPUT_BUFFER_LENGTH];
char scpi_vxi11_input_buffer[SCPI_INPUT_BUFFER_LENGTH];
scpi_error_t scpi_error_queue_data[SCPI_ERROR_QUEUE_SIZE];

scpi_t scpi_context;
scpi_t scpi_hislip_context;
scpi_t scpi_vxi11_context;
