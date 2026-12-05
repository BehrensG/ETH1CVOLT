/*
 * vxi11.c
 *
 *  Created on: Dec 5, 2026
 *      Author: grzegorz
 */

#include "portmap.h"
#include "vxi11.h"
#include "scpi_def.h"
#include "app_azure_rtos.h"
#include "nxd_bsd.h"

// ----------------------------------------------------------------------------

#define VXI11_SERVER_THREAD_STACKSIZE 2048
#define VXI11_BUFFER_SIZE 1024

#define CREATE_LINK       10
#define DEVICE_WRITE      11
#define DEVICE_READ       12
#define DEVICE_READ_STB   13
#define DEVICE_TRIGGER    14
#define DEVICE_CLEAR      15
#define DESTROY_LINK      23

// ----------------------------------------------------------------------------

extern char scpi_vxi11_input_buffer[SCPI_INPUT_BUFFER_LENGTH];
extern scpi_t scpi_vxi11_context;
extern scpi_interface_t scpi_vxi11_interface;

// ----------------------------------------------------------------------------

TX_THREAD vxi11_server_thread;

// ----------------------------------------------------------------------------

__attribute__((aligned(4))) int8_t vxi11_server_thread_stack[VXI11_SERVER_THREAD_STACKSIZE];


// ----------------------------------------------------------------------------

static void put_u32(uint8_t *buf, size_t *offset, uint32_t val)
{
  uint32_t net_val = htonl(val);
  memcpy(buf + *offset, &net_val, 4);
  *offset += 4;
}

// ----------------------------------------------------------------------------

static uint32_t get_u32(const uint8_t *buf, size_t offset)
{
  uint32_t net_val;
  memcpy(&net_val, buf + offset, 4);
  return ntohl(net_val);
}

// ----------------------------------------------------------------------------

static void put_opaque(uint8_t *buf, size_t *offset, const void *data,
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

static size_t begin_rpc_reply(uint8_t *buf, uint32_t xid)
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

static size_t finish_tcp_record(uint8_t *buf, size_t total_len)
{
  uint32_t rpc_len = (uint32_t) (total_len - 4);
  uint32_t rec_mark = htonl(0x80000000U | rpc_len); /* Last fragment bit + length */
  memcpy(buf, &rec_mark, 4);
  return total_len;
}

// ----------------------------------------------------------------------------

size_t pack_create_link_reply(uint8_t *buf, uint32_t xid, int32_t error,
                              int32_t lid, uint32_t max_recv_size)
{
  size_t off = begin_rpc_reply(buf, xid);
  put_u32(buf, &off, (uint32_t) error);
  put_u32(buf, &off, (uint32_t) lid);
  put_u32(buf, &off, 0); /* abortPort (0 if unused) */
  put_u32(buf, &off, max_recv_size); /* e.g., 1024 or 4096 */
  return finish_tcp_record(buf, off);
}

// ----------------------------------------------------------------------------

size_t pack_device_write_reply(uint8_t *buf, uint32_t xid, int32_t error,
                               uint32_t bytes_written)
{
  size_t off = begin_rpc_reply(buf, xid);
  put_u32(buf, &off, (uint32_t) error);
  put_u32(buf, &off, bytes_written);
  return finish_tcp_record(buf, off);
}

// ----------------------------------------------------------------------------

size_t pack_device_read_reply(uint8_t *buf, uint32_t xid, int32_t error,
                              int32_t reason, char *data, uint32_t data_len)
{
  size_t off = begin_rpc_reply(buf, xid);
  put_u32(buf, &off, (uint32_t) error);
  put_u32(buf, &off, (uint32_t) reason); /* 1=REQCNT, 2=CHR, 4=END */
  put_opaque(buf, &off, data, data_len);
  return finish_tcp_record(buf, off);
}

// ----------------------------------------------------------------------------

size_t pack_error_reply(uint8_t *buf, uint32_t xid, int32_t error)
{
  size_t off = begin_rpc_reply(buf, xid);
  put_u32(buf, &off, (uint32_t) error);
  return finish_tcp_record(buf, off);
}

// ----------------------------------------------------------------------------

static int recv_exact(int sock, void *buf, size_t len)
{
  size_t got = 0;
  while (got < len)
  {
    ssize_t n = recv(sock, (uint8_t*) buf + got, len - got, 0);
    if (n <= 0)
      return -1;
    got += (size_t) n;
  }
  return 0;
}

// ----------------------------------------------------------------------------

static int recv_tcp_record(int sock, uint8_t *buf, size_t max_buf)
{
  uint8_t hdr[4];
  if (recv_exact(sock, hdr, 4) < 0)
    return -1;
  uint32_t msg_len = get_u32(hdr, 0) & 0x7FFFFFFFU;
  if (msg_len > max_buf)
    return -1;
  if (recv_exact(sock, buf, msg_len) < 0)
    return -1;
  return (int) msg_len;
}

// ----------------------------------------------------------------------------

uint8_t rx[VXI11_BUFFER_SIZE];
uint8_t tx[VXI11_BUFFER_SIZE];
char pending_reply[VXI11_BUFFER_SIZE] =
{ 0 };
char cmd[1024] =
{ 0 };

// ----------------------------------------------------------------------------

void handle_client(int client_sock)
{

  uint32_t pending_len = 0;
  char cmd[1024];
  scpi_tx_t *ctx = (scpi_tx_t*) scpi_vxi11_context.user_context;
  while (1)
  {
    int msg_len = recv_tcp_record(client_sock, rx, sizeof(rx));
    if (msg_len < 40)
      break; /* Minimum ONC/RPC call header is 40 bytes */

    uint32_t xid = get_u32(rx, 0);
    uint32_t proc = get_u32(rx, 20);

    /* Compute dynamic offset past variable-length RPC cred & verf */
    uint32_t cred_len = get_u32(rx, 28);
    size_t verf_off = 32 + ((cred_len + 3) & ~3U);
    uint32_t verf_len = get_u32(rx, verf_off + 4);
    size_t body_off = verf_off + 8 + ((verf_len + 3) & ~3U);

    size_t tx_len = 0;

    switch (proc)
    {
      case CREATE_LINK: {
        tx_len = pack_create_link_reply(tx, xid, 0, 1 /* lid=1 */, 1024);
        break;
      }
      case DEVICE_WRITE: {
        /* Device_WriteParms: lid(0), io_to(4), lock_to(8), flags(12), data_len(16), data(20) */
        uint32_t data_len = get_u32(rx, body_off + 16);
        memcpy(&cmd, (const char*) (rx + body_off + 20), data_len);
        cmd[data_len] = '\n';

        SCPI_Input(&scpi_vxi11_context, cmd,
                   data_len + strlen(SCPI_LINE_ENDING));
        /* Prepare response for the upcoming DEVICE_READ */
        pending_len = ctx->len;
        memcpy(pending_reply, ctx->data, ctx->len);
        ctx->len = 0;
        memset(ctx->data,0,VXI11_BUFFER_SIZE);
        tx_len = pack_device_write_reply(tx, xid, 0, data_len);
        break;
      }
      case DEVICE_READ: {
        /* Device_ReadParms: lid(0), requestSize(4), io_to(8), lock_to(12), flags(16), termChar(20) */
        uint32_t req_size = get_u32(rx, body_off + 4);
        uint32_t send_len = (pending_len < req_size) ? pending_len : req_size;
        int32_t reason =
            (send_len == pending_len) ? 4 /* RX_END */: 1 /* RX_REQCNT */;

        tx_len = pack_device_read_reply(tx, xid, 0, reason, pending_reply,
                                        send_len);
        pending_len = 0; /* Clear buffer after sending */
        break;
      }
      case DESTROY_LINK: {
        tx_len = pack_error_reply(tx, xid, 0);
        break;
      }
      default:
        tx_len = pack_error_reply(tx, xid, 1 /* SYNTAX_ERROR / unsupported */);
        break;
    }

    if (tx_len > 0)
    {
      send(client_sock, tx, tx_len, 0);
    }
  }
}

// ----------------------------------------------------------------------------

static void vxi11_server_thread_entry(ULONG thread_input)
{
  struct sockaddr_in server_addr, client_addr;
  int32_t addr_len = sizeof(client_addr);
  int32_t server_sock;
  int32_t client_socket;
  static scpi_tx_t scpi_tx;

  server_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (server_sock < 0)
  {
    return;
  }

  SCPI_Init(&scpi_vxi11_context, scpi_commands, &scpi_vxi11_interface,
            scpi_units_def, SCPI_IDN1, SCPI_IDN2, SCPI_IDN3, SCPI_IDN4,
            scpi_vxi11_input_buffer, SCPI_INPUT_BUFFER_LENGTH,
            scpi_error_queue_data, SCPI_ERROR_QUEUE_SIZE);

  scpi_vxi11_context.user_context = (void*) &scpi_tx;

  memset(&server_addr, 0, sizeof(server_addr));
  server_addr.sin_family = AF_INET;
  server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  server_addr.sin_port = htons(VXI11_PORT);

  if (bind(server_sock, (struct sockaddr*) &server_addr, sizeof(server_addr))
      < 0)
  {
    soc_close(server_sock);
    return;
  }

  if (listen(server_sock, 1) < 0)
  {
    soc_close(server_sock);
    return;
  }

  while (1)
  {
    client_socket = accept(server_sock, (struct sockaddr*) &client_addr,
                           &addr_len);

      tx_thread_sleep(10);
      handle_client(client_socket);
      soc_close(client_socket);
  }
}

// ----------------------------------------------------------------------------

void vxi11_server_start(void)
{

  uint32_t status = TX_SUCCESS;

  status = tx_thread_create(&vxi11_server_thread, "VXI11 Server Thread",
                            vxi11_server_thread_entry, 0,
                            vxi11_server_thread_stack,
                            VXI11_SERVER_THREAD_STACKSIZE, 9, 1,
                            TX_NO_TIME_SLICE, TX_AUTO_START);

}
