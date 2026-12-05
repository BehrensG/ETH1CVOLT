/*
 * udp.c
 *
 *  Created on: May 24, 2024
 *      Author: grzegorz
 */

#include "string.h"
#include "stddef.h"
#include "stdint.h"

#include "rpc.h"
#include "portmap.h"
#include "app_azure_rtos.h"
#include "nxd_bsd.h"
#include "vxi11.h"

#define PMAP_PORT         (uint16_t)111
#define PMAP_PROG         (uint32_t)100000
#define PMAP_VERS         (uint32_t)2
#define PMAP_VERS_PROTO   (uint32_t)2
#define PMAP_VERS_ORIG    (uint32_t)1
#define PMAP_NULL         (uint32_t)0
#define PMAP_SET          (uint32_t)1
#define PMAP_UNSET        (uint32_t)2
#define PMAP_GET_PORT     (uint32_t)3
#define PMAP_DUMP         (uint32_t)4
#define PMAP_CALL_IT      (uint32_t)5

#pragma pack(push, 1)

typedef struct pmap
{
  uint32_t pm_prog;
  uint32_t pm_vers;
  uint32_t pm_prot;
  uint32_t pm_port;
} pmap_t;

#pragma pack(pop)

typedef struct
{
  struct sockaddr_in server_addr;
  struct sockaddr_in client_addr;
  int32_t socket;
  int32_t client_addr_len;
} pmap_udp_t;

typedef struct
{
  struct sockaddr_in server_addr;
  struct sockaddr_in client_addr;
  int32_t client_socket;
  int32_t server_socket;
  int32_t addr_len;
  char data[1024];
  int32_t data_len;
} pmap_tcp_t;

typedef struct
{
  pmap_udp_t udp;
  pmap_tcp_t tcp;

} pmap_server_t;

typedef enum
{
  PMAP_NEW_UDP_DATA,
  PMAP_NEW_TCP_DATA,
  PMAP_CLOSE_TCP

} pmap_state_t;

static int32_t pmap_tcp_send(pmap_tcp_t *pmap_tcp, rpc_msg_reply_t *reply,
                             uint32_t vxi11_port)
{

  rpc_header_t header;

  int32_t len;

  size_t rpc_sizes[] =
  { sizeof(rpc_header_t), sizeof(rpc_msg_reply_t), sizeof(uint32_t) };

  size_t rpc_sum = rpc_sum_size(rpc_sizes,
                                sizeof(rpc_sizes) / sizeof(rpc_sizes[0]));

  header.data = (rpc_sum - rpc_sizes[0]) | RPC_HEADER_LAST;
  header.data = htonl(header.data);

  void *rpc_sources[] =
  { &header, reply, &vxi11_port };

  if (NULL != pmap_tcp->data)
  {

    rpc_copy_memory(pmap_tcp->data, rpc_sources, rpc_sizes,
                    sizeof(rpc_sizes) / sizeof(rpc_sizes[0]));

    len = send(pmap_tcp->client_socket, pmap_tcp->data, rpc_sum, 0);

  }

  return len;

}

static int32_t pmap_tcp_recv(pmap_tcp_t *pmap_tcp, rpc_msg_call_t *rcp_msg)
{

  rpc_header_t header;

  pmap_tcp->data_len = recv(pmap_tcp->client_socket, pmap_tcp->data,
                            sizeof(pmap_tcp->data) - 1, 0);
  if (0 > pmap_tcp->data_len)
  {
    soc_close(pmap_tcp->client_socket);
    return PMAP_NULL ;
  }

  rpc_parser(pmap_tcp->data, pmap_tcp->data_len, &header, rcp_msg);

  if ((CALL == rcp_msg->rm_direction))
  {
    if (PMAP_GET_PORT == rcp_msg->ru.RM_cmb.cb_proc)
    {
      return rcp_msg->ru.RM_cmb.cb_proc;
      /* err = pmap_getport_proc(pmap_tcp->client_socket, &rcp_msg, pmap_tcp->data,
       pmap_tcp->data_len, PMAP_TCP);*/
    }
  }

  return PMAP_NULL ;

}

static int32_t pmap_tcp_get_port(pmap_tcp_t *pmap_tcp, rpc_msg_call_t *rcp_msg)
{
  pmap_t pmap;
  int32_t err;

  uint32_t vxi11_port = VXI11_PORT;
  rpc_msg_reply_t reply;

  size_t offset = sizeof(rpc_msg_call_t);
  size_t size = 0;

  if (pmap_tcp->data_len > offset)
  {
    size = pmap_tcp->data_len - offset;
    memcpy(&pmap, pmap_tcp->data[offset], size);

    pmap.pm_prog = ntohl(pmap.pm_prog);
    pmap.pm_vers = ntohl(pmap.pm_vers);
    pmap.pm_prot = ntohl(pmap.pm_prot);
    pmap.pm_port = ntohl(pmap.pm_port);

    vxi11_port = htonl(vxi11_port);

    //err = rpc_reply(&reply, call, MSG_ACCEPTED);
    reply = rpc_reply(rcp_msg->rm_xid, MSG_ACCEPTED);

    err = pmap_tcp_send(pmap_tcp, &reply, vxi11_port);

  }
  return err;
}

static void pmap_tcp_server_entry(ULONG thread_input)
{
  int32_t status;
  pmap_tcp_t pmap_tcp;
  rpc_msg_call_t rcp_msg;
  uint8_t connected = 0;
  pmap_tcp.addr_len = sizeof(pmap_tcp.client_addr);
  pmap_tcp.server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);

  if (pmap_tcp.server_socket < 0)
  {
    return;
  }

  memset(&pmap_tcp.server_addr, 0, sizeof(pmap_tcp.server_addr));
  pmap_tcp.server_addr.sin_family = AF_INET;
  pmap_tcp.server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  pmap_tcp.server_addr.sin_port = htons(PMAP_PORT);

  status = bind(pmap_tcp.server_socket,
                (struct sockaddr*) &pmap_tcp.server_addr,
                sizeof(pmap_tcp.server_addr));

  if (NX_SOC_ERROR == status)
  {
    soc_close(pmap_tcp.server_socket);
    return;
  }

  if (listen(pmap_tcp.server_socket, 1) < 0)
  {
    soc_close(pmap_tcp.server_socket);
    return;
  }

  while (1)
  {
    pmap_tcp.client_socket = accept(pmap_tcp.server_socket,
                                    (struct sockaddr*) &pmap_tcp.client_addr,
                                    &pmap_tcp.addr_len);
    if (pmap_tcp.client_socket < 0)
    {
      tx_thread_sleep(10);
      continue;
    }
    connected = 1;
    while (connected)
    {
      switch (pmap_tcp_recv(&pmap_tcp, &rcp_msg))
      {
        case PMAP_GET_PORT :
          pmap_tcp_get_port(&pmap_tcp, &rcp_msg);
          break;
        case PMAP_NULL :
          connected = 0;
          break;
        default:
          tx_thread_sleep(10);
      }
    }
  }
}

TX_THREAD pmap_tcp_thread;
char pmap_tcp_thread_stack[4096];

void pmap_server_init(void)
{
  tx_thread_create(&pmap_tcp_thread, "PMAP TCP Thread", pmap_tcp_server_entry,
                   0, pmap_tcp_thread_stack, 4096, 12, 1, TX_NO_TIME_SLICE,
                   TX_AUTO_START);
}
