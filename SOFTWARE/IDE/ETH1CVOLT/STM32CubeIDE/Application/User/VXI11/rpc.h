/*
 * rpc.h
 *
 *  Created on: May 24, 2024
 *      Author: grzegorz
 */

#ifndef VXI11_INC_RPC_H_
#define VXI11_INC_RPC_H_

#include "stdint.h"
#include "stddef.h"
#include "app_azure_rtos.h"
#include "nxd_bsd.h"
#include "nx_port.h"

void put_u32(uint8_t *buf, size_t *offset, uint32_t val);
uint32_t get_u32(const uint8_t *buf, size_t offset);
void put_opaque(uint8_t *buf, size_t *offset, const void *data, uint32_t len);
size_t begin_rpc_reply(uint8_t *buf, uint32_t xid);
size_t finish_tcp_record(uint8_t *buf, size_t total_len);

#endif /* VXI11_INC_RPC_H_ */
