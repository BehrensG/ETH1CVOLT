/*
 * udp.c
 *
 *  Created on: May 24, 2024
 *      Author: grzegorz
 */

#include "rpc.h"
#include "portmap.h"
#include "vxi11.h"

// ----------------------------------------------------------------------------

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

#define PMAP_THREAD_STACK 2048

// ----------------------------------------------------------------------------

TX_THREAD pmap_tcp_thread;
TX_THREAD pmap_udp_thread;

char pmap_tcp_thread_stack[PMAP_THREAD_STACK];
char pmap_udp_thread_stack[PMAP_THREAD_STACK];

// ----------------------------------------------------------------------------

static void pmap_tcp_server_entry(ULONG thread_input)
{
  int32_t status;
  struct sockaddr_in server_addr;
  struct sockaddr_in client_addr;
  int32_t client_socket;
  int32_t server_socket;
  int32_t addr_len;
  uint32_t len;
  char data[512];
  uint32_t off = 0;
  uint32_t xid;
  uint32_t proc;

  addr_len = sizeof(client_addr);
  server_socket = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);

  if (server_socket < 0)
  {
    return;
  }

  memset(&server_addr, 0, sizeof(server_addr));
  server_addr.sin_family = AF_INET;
  server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  server_addr.sin_port = htons(PMAP_PORT);

  status = bind(server_socket, (struct sockaddr*) &server_addr,
                sizeof(server_addr));

  status == listen(server_socket, 1);

  while (1)
  {
    client_socket = accept(server_socket, (struct sockaddr*) &client_addr,
                           &addr_len);
    if (0 < client_socket)
    {
      len = recv(client_socket, data, sizeof(data) - 1, 0);
      if (0 > len)
      {
        soc_close(client_socket);
        return PMAP_NULL ;
      }

      xid = get_u32(data, 4);
      proc = get_u32(data, 24);

      if (PMAP_GET_PORT == proc)
      {
        memset(data, 0, sizeof(data) / sizeof(data[0]));
        off = begin_rpc_reply(data, xid);
        put_u32(data, &off, VXI11_PORT);
        finish_tcp_record(data, off);
        len = send(client_socket, data, off, 0);
      }
    }
    tx_thread_sleep(10);
  }
}

// ----------------------------------------------------------------------------

static void pmap_udp_server_entry(ULONG thread_input)
{
  int32_t status;
  struct sockaddr_in server_addr;
  struct sockaddr_in client_addr;
  int32_t client_socket;
  int32_t server_socket;
  int32_t addr_len;
  uint32_t len;
  uint8_t data[512];
  uint32_t off = 0;
  uint32_t xid;

  addr_len = sizeof(client_addr);
  server_socket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

  if (server_socket < 0)
  {
    return;
  }

  memset(&server_addr, 0, sizeof(server_addr));
  server_addr.sin_family = AF_INET;
  server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  server_addr.sin_port = htons(PMAP_PORT);

  status = bind(server_socket, (struct sockaddr*) &server_addr,
                sizeof(server_addr));

  while (1)
  {
    len = recvfrom(server_socket, data, sizeof(data), 0,
                   (struct sockaddr*) &client_addr, &addr_len);

    if (0 < len)
    {
      xid = get_u32(data, 4);

      memset(data, 0, sizeof(data) / sizeof(data[0]));
      off = begin_rpc_reply(data, xid);
      put_u32(data, &off, VXI11_PORT);
      finish_tcp_record(data, off);

      sendto(server_socket, data, off, 0, (struct sockaddr*) &client_addr,
             addr_len);
    }
    tx_thread_sleep(10);

  }
}

// ----------------------------------------------------------------------------

void pmap_server_init(void)
{
  uint32_t status = TX_SUCCESS;

  status = tx_thread_create(&pmap_tcp_thread, "PMAP TCP Thread", pmap_tcp_server_entry,
                   0, pmap_tcp_thread_stack, PMAP_THREAD_STACK, 12, 1,
                   TX_NO_TIME_SLICE, TX_AUTO_START);

  status = tx_thread_create(&pmap_udp_thread, "PMAP UDP Thread", pmap_udp_server_entry,
                   0, pmap_udp_thread_stack, PMAP_THREAD_STACK, 13, 1,
                   TX_NO_TIME_SLICE, TX_AUTO_START);
}
