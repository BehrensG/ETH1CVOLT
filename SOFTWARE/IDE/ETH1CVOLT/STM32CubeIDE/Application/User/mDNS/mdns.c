/*
 * mdns.c
 *
 *  Created on: Nov 28, 2026
 *      Author: grzegorz
 */

#include "tx_api.h"
#include "nx_api.h"
#include "nxd_mdns.h"

extern NX_IP NetXDuoEthIpInstance;

NX_MDNS mdns;

/* Packet pool configuration */
#define PACKET_PAYLOAD_SIZE   1536
#define PACKET_COUNT          16
#define PACKET_POOL_SIZE      (4*2048)

__attribute__((aligned(4)))      UCHAR mdns_stack[2048];
__attribute__((aligned(4)))      UCHAR local_service_cache[2048];
__attribute__((aligned(4)))      UCHAR peer_service_cache[2048];
__attribute__((aligned(4)))      UCHAR lxi_mdns_thread_stack[2048];

extern NX_PACKET_POOL NxAppPool;

TX_THREAD lxi_mdns_thread;

void lxi_mdns_thread_entry(ULONG thread_input) {
  UINT status;
  ULONG actual_status;

  status = nx_mdns_create(&mdns, &NetXDuoEthIpInstance, &NxAppPool, 6,
                          mdns_stack, sizeof(mdns_stack),
                          (UCHAR*) "GB-ETH1CVLOT-SN12345", local_service_cache,
                          sizeof(local_service_cache), peer_service_cache,
                          sizeof(peer_service_cache),
                          NX_NULL);
  if (status != NX_SUCCESS) {
    return;
  }

  status = nx_mdns_service_announcement_timing_set(&mdns, 100, /* t: 100 ticks (1s) initial announcement interval */
                                                   2, /* p: 2 packets per announcement burst (RFC 6762 recommends >= 2) */
                                                   1, /* k: 1 (no exponential stretch between bursts) */
                                                   100, /* retrans_interval: 100 ticks (1s) between the 2 packets in a burst */
                                                   6000, /* period_interval: 6000 ticks (60s) repeat cycle */
                                                   0xFFFFFFFF /* max_time: repeat indefinitely */
                                                   );

  if (status != NX_SUCCESS) {
    return;
  }

  status = nx_mdns_enable(&mdns, 0);
  if (status != NX_SUCCESS) {
    return;
  }

  /* 3. Register _lxi._tcp service (Points to LXI identification XML) */
  nx_mdns_service_add(&mdns, (UCHAR*) "GB ETH1CVLOT (SN12345)", /* Instance Name */
                      (UCHAR*) "_lxi._tcp", /* Service Type */
                      NX_NULL, /* Subtype */
                      (UCHAR*) "txtvers=1;path=/lxi/identification", /* TXT Record */
                      120, /* TTL (seconds) */
                      0, /* Priority */
                      0, /* Weight */
                      80, /* HTTP Port */
                      NX_TRUE, /* Unique service */
                      0); /* Interface 0 */

  /* 4. Register _http._tcp service (Device Web UI) */
  nx_mdns_service_add(&mdns, (UCHAR*) "GB ETH1CVLOT (SN12345)",
                      (UCHAR*) "_http._tcp",
                      NX_NULL,
                      (UCHAR*) "path=/", 120, 0, 0, 80,
                      NX_TRUE,
                      0);

  /* 5. Register SCPI-RAW control service on standard port 5025 */
  nx_mdns_service_add(&mdns, (UCHAR*) "GB ETH1CVLOT (SN12345)",
                      (UCHAR*) "_scpi-raw._tcp",
                      NX_NULL,
                      NX_NULL, 120, 0, 0, 5025,
                      NX_TRUE,
                      0);

  nx_mdns_service_add(&mdns, (UCHAR*) "GB ETH1CVLOT (SN12345)",
                      (UCHAR*) "_hislip._tcp",
                      NX_NULL,
                      NX_NULL, 120, 0, 0, 4880,
                      NX_TRUE,
                      0);
  while (1) {
    tx_thread_sleep(100);
  }
}

// mDNS must be always called in a thread

void lxi_mdns_thread_init(void) {
  tx_thread_create(&lxi_mdns_thread, "LXI mDNS Thread", lxi_mdns_thread_entry,
                   0, lxi_mdns_thread_stack, 2048, 10, 1, TX_NO_TIME_SLICE,
                   TX_AUTO_START);
}
