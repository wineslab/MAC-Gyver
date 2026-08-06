/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — UDP transport helpers
 */

#ifndef MACEMU_TRANSPORT_H
#define MACEMU_TRANSPORT_H

#include <netinet/in.h>
#include <stdint.h>

/* Create a non-blocking UDP socket bound to the given port. Returns fd or -1. */
int macemu_udp_socket(uint16_t bind_port);

/* Send a message to the given address. Returns bytes sent or -1. */
int macemu_udp_send(int sockfd, const struct sockaddr_in *dest, const void *buf, size_t len);

/* Non-blocking receive. Returns bytes received, 0 if nothing available, or -1 on error. */
int macemu_udp_recv(int sockfd, void *buf, size_t maxlen, struct sockaddr_in *from);

/* Fill a sockaddr_in for localhost:port */
void macemu_addr(struct sockaddr_in *addr, uint16_t port);

/* Fill a sockaddr_in for multicast_addr:port */
void macemu_mcast_addr(struct sockaddr_in *addr, uint16_t port, const char *mcast_ip);

/* Configure an existing socket for multicast TX on loopback */
void macemu_mcast_tx_setup(int sockfd);

/* Create a non-blocking multicast RX socket: bind port, join group on loopback */
int macemu_mcast_rx_socket(uint16_t port, const char *mcast_ip);

/* Counter of UDP send drops (EAGAIN on non-blocking socket) */
extern int macemu_udp_send_drops;

/* Get UE RX port for a given ue_id: MACEMU_UE_PORT_BASE + 2*ue_id */
static inline uint16_t macemu_ue_rx_port(uint8_t ue_id)
{
  return 3611 + 2 * ue_id;
}

/* Get UE TX port for a given ue_id: MACEMU_UE_PORT_BASE + 2*ue_id + 1 */
static inline uint16_t macemu_ue_tx_port(uint8_t ue_id)
{
  return 3611 + 2 * ue_id + 1;
}

#endif /* MACEMU_TRANSPORT_H */
