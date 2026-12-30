// SPDX-License-Identifier: BSD-3-Clause
// lwIP settings, for the car and for test/net. From the pico-examples.

#ifndef LWIPOPTS_H
#define LWIPOPTS_H

#define NO_SYS                     1
#define LWIP_SOCKET                0
#define LWIP_NETCONN               0
#define MEM_LIBC_MALLOC            0
#define MEM_ALIGNMENT              __SIZEOF_POINTER__
#define MEM_SIZE                   4000
#define MEMP_NUM_TCP_SEG           32
#define MEMP_NUM_TCP_PCB           8
#define MEMP_NUM_ARP_QUEUE         10
#define PBUF_POOL_SIZE             24
#define LWIP_ARP                   1
#define LWIP_ETHERNET              1
#define LWIP_ICMP                  1
#define LWIP_RAW                   0
#define TCP_MSS                    1460
#define TCP_WND                    (8 * TCP_MSS)
#define TCP_SND_BUF                (4 * TCP_MSS)
#define TCP_SND_QUEUELEN           ((4 * (TCP_SND_BUF) + (TCP_MSS - 1)) / (TCP_MSS))
#define TCP_LISTEN_BACKLOG         1
#define LWIP_NETIF_STATUS_CALLBACK 1
#define LWIP_NETIF_LINK_CALLBACK   1
#define LWIP_NETIF_HOSTNAME        1
#define LWIP_NETIF_TX_SINGLE_PBUF  1
#define LWIP_CHKSUM_ALGORITHM      3
#define LWIP_IPV4                  1
#define LWIP_TCP                   1
#define LWIP_UDP                   1
#define LWIP_DHCP                  1 // the Wi-Fi driver refers to it
#define LWIP_DNS                   0
#define LWIP_STATS                 0

#endif // LWIPOPTS_H
