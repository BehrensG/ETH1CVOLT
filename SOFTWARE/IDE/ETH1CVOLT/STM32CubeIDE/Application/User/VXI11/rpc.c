/*
 * rpc.c
 *
 *  Created on: May 25, 2024
 *      Author: grzegorz
 */

#include "string.h"
#include "stddef.h"
#include "tx_port.h"
#include "nx_port.h"

#include "rpc.h"

// ----------------------------------------------------------------------------
static void rcp_call_swap(rpc_msg_call_t *rpc_msg)
{
  rpc_msg->rm_direction = htonl(rpc_msg->rm_direction);
  rpc_msg->rm_xid = htonl(rpc_msg->rm_xid);
  rpc_msg->ru.RM_cmb.cb_cred.oa_flavor = htonl(
      rpc_msg->ru.RM_cmb.cb_cred.oa_flavor);
  rpc_msg->ru.RM_cmb.cb_cred.oa_length = htonl(
      rpc_msg->ru.RM_cmb.cb_cred.oa_length);
  rpc_msg->ru.RM_cmb.cb_proc = htonl(rpc_msg->ru.RM_cmb.cb_proc);
  rpc_msg->ru.RM_cmb.cb_prog = htonl(rpc_msg->ru.RM_cmb.cb_prog);
  rpc_msg->ru.RM_cmb.cb_rpcvers = htonl(rpc_msg->ru.RM_cmb.cb_rpcvers);
  rpc_msg->ru.RM_cmb.cb_verf.oa_flavor = htonl(
      rpc_msg->ru.RM_cmb.cb_verf.oa_flavor);
  rpc_msg->ru.RM_cmb.cb_verf.oa_length = htonl(
      rpc_msg->ru.RM_cmb.cb_verf.oa_length);
  rpc_msg->ru.RM_cmb.cb_vers = htonl(rpc_msg->ru.RM_cmb.cb_vers);
}
// ----------------------------------------------------------------------------
static void rcp_reply_swap(rpc_msg_reply_t *rpc_msg)
{
  rpc_msg->rm_direction = htonl(rpc_msg->rm_direction);
  rpc_msg->rm_xid = htonl(rpc_msg->rm_xid);
  rpc_msg->ru.RM_rmb.rp_stat = htonl(rpc_msg->ru.RM_rmb.rp_stat);
  rpc_msg->ru.RM_rmb.ru.RP_ar.ar_verf.oa_flavor = htonl(
      rpc_msg->ru.RM_rmb.ru.RP_ar.ar_verf.oa_flavor);
  rpc_msg->ru.RM_rmb.ru.RP_ar.ar_verf.oa_length = htonl(
      rpc_msg->ru.RM_rmb.ru.RP_ar.ar_verf.oa_length);
  rpc_msg->ru.RM_rmb.ac_stat = htonl(rpc_msg->ru.RM_rmb.ac_stat);
}
// ----------------------------------------------------------------------------
int32_t rpc_udp_call(void *data, uint16_t len, rpc_msg_call_t *call)
{
  int32_t err = VXI11_ERR_OK;
  size_t rpc_msg_size = sizeof(rpc_msg_call_t);

  if (len >= rpc_msg_size)
  {
    memcpy(call, data, rpc_msg_size);
    rcp_call_swap(call);
  }

  return err;

}
// ----------------------------------------------------------------------------
int32_t rpc_tcp_call_parser(void *data, uint16_t len, rpc_msg_call_t *call,
                            rpc_header_t *header)
{
  int32_t err = VXI11_ERR_OK;
  size_t rpc_msg_size = sizeof(rpc_msg_call_t);
  size_t rpc_header_size = sizeof(rpc_header_t);

  if (len >= rpc_msg_size)
  {
    memcpy(header, data, RPC_HEADER_SIZE);
    header->data = ntohl(header->data);
    memcpy(call, data + RPC_HEADER_SIZE, rpc_msg_size);
    rcp_call_swap(call);
  }

  return err;

}
// ----------------------------------------------------------------------------
size_t rpc_sum_size(size_t *sizes, size_t len)
{
  size_t sum = 0;

  for (uint8_t i = 0; i < len; i++)
  {
    sum += sizes[i];
  }

  return sum;
}
// ----------------------------------------------------------------------------
void rpc_copy_memory(int8_t *destination, void **sources, size_t *sizes,
                     uint32_t num_sources)
{
  size_t offset = 0;
  for (uint32_t i = 0; i < num_sources; i++)
  {
    memcpy(destination + offset, sources[i], sizes[i]);
    offset += sizes[i];
  }
}
// ----------------------------------------------------------------------------
void rpc_parser(void *data, uint16_t len, rpc_header_t *header,
                rpc_msg_call_t *rpc_msg)
{
  uint32_t offset = 0;

  if (NULL != header)
  {
    memcpy(header, data, RPC_HEADER_SIZE);
    header->data = ntohl(header->data);
    offset = RPC_HEADER_SIZE;
  }

  memcpy(rpc_msg, data + offset, sizeof(rpc_msg_call_t));

  rcp_call_swap(rpc_msg);
}
// ----------------------------------------------------------------------------
rpc_msg_reply_t rpc_reply(uint32_t xid, uint32_t rp_stat)
{
  rpc_msg_reply_t reply;

  memset(&reply, 0, sizeof(rpc_msg_reply_t));

  reply.rm_xid = xid;
  reply.rm_direction = REPLY;
  reply.ru.RM_rmb.rp_stat = rp_stat;

  reply.ru.RM_rmb.ru.RP_ar.ar_verf.oa_flavor = 0;
  reply.ru.RM_rmb.ac_stat = 0;

  rcp_reply_swap(&reply);

  return reply;

}
