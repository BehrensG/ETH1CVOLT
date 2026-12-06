/*
 * rpc.c
 *
 *  Created on: May 25, 2024
 *      Author: grzegorz
 */


#include "rpc.h"

// ----------------------------------------------------------------------------

void put_u32(uint8_t *buf, size_t *offset, uint32_t val)
{
  uint32_t net_val = htonl(val);
  memcpy(buf + *offset, &net_val, 4);
  *offset += 4;
}

// ----------------------------------------------------------------------------

uint32_t get_u32(const uint8_t *buf, size_t offset)
{
  uint32_t net_val;
  memcpy(&net_val, buf + offset, 4);
  return ntohl(net_val);
}

// ----------------------------------------------------------------------------

void put_opaque(uint8_t *buf, size_t *offset, const void *data,
                       uint32_t len)
{
  put_u32(buf, offset, len);
  if (len > 0)
  {
    memcpy(buf + *offset, data, len);
    *offset += len;
  }
  uint32_t pad = (4 - (len % 4)) % 4;
  if (pad > 0)
  {
    memset(buf + *offset, 0, pad);
    *offset += pad;
  }
}

// ----------------------------------------------------------------------------

size_t begin_rpc_reply(uint8_t *buf, uint32_t xid)
{
  size_t off = 4; /* Reserve 0..3 for 4-byte TCP Record Marking */
  put_u32(buf, &off, xid);
  put_u32(buf, &off, 1); /* msg_type = REPLY (1) */
  put_u32(buf, &off, 0); /* reply_stat = MSG_ACCEPTED (0) */
  put_u32(buf, &off, 0); /* verf flavor = AUTH_NONE */
  put_u32(buf, &off, 0); /* verf len = 0 */
  put_u32(buf, &off, 0); /* accept_stat = SUCCESS (0) */
  return off; /* Always 28 bytes (4B record mark + 24B RPC reply header) */
}

// ----------------------------------------------------------------------------

size_t finish_tcp_record(uint8_t *buf, size_t total_len)
{
  uint32_t rpc_len = (uint32_t) (total_len - 4);
  uint32_t rec_mark = htonl(0x80000000U | rpc_len); /* Last fragment bit + length */
  memcpy(buf, &rec_mark, 4);
  return total_len;
}
