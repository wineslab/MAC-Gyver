/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * MAC Emulator — UDP transport helpers
 */

#define _GNU_SOURCE

#include "macemu_transport.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <unistd.h>

int macemu_udp_socket(uint16_t bind_port)
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0)
    return -1;

  /* Allow address reuse */
  int opt = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

  /* Large socket buffers: with MCS 28 and 106 PRBs, each MAC PDU is ~12KB.
   * At 14 DL slots per 10ms frame, the gNB sends ~168KB/frame (16.8MB/s).
   * Default buffer sizes (~208KB) hold barely 1 frame, causing silent drops
   * on non-blocking sockets (sendto returns EAGAIN, packets lost).
   * Use 4MB for both send and receive. */
  int bufsize = 4 * 1024 * 1024;
  setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &bufsize, sizeof(bufsize));
  setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &bufsize, sizeof(bufsize));

  /* Bind */
  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(bind_port);
  if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    close(fd);
    return -1;
  }

  /* Non-blocking */
  int flags = fcntl(fd, F_GETFL, 0);
  fcntl(fd, F_SETFL, flags | O_NONBLOCK);

  return fd;
}

/* Global send-drop counter — checked by slot threads in periodic reports */
int macemu_udp_send_drops = 0;

int macemu_udp_send(int sockfd, const struct sockaddr_in *dest, const void *buf, size_t len)
{
  int n = sendto(sockfd, buf, len, 0, (const struct sockaddr *)dest, sizeof(*dest));
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    macemu_udp_send_drops++;
  return n;
}

int macemu_udp_recv(int sockfd, void *buf, size_t maxlen, struct sockaddr_in *from)
{
  socklen_t fromlen = from ? sizeof(*from) : 0;
  int n = recvfrom(sockfd, buf, maxlen, 0,
                   from ? (struct sockaddr *)from : NULL,
                   from ? &fromlen : NULL);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK)
      return 0; /* nothing available */
    return -1;
  }
  return n;
}

void macemu_addr(struct sockaddr_in *addr, uint16_t port)
{
  memset(addr, 0, sizeof(*addr));
  addr->sin_family = AF_INET;
  addr->sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr->sin_port = htons(port);
}

void macemu_mcast_addr(struct sockaddr_in *addr, uint16_t port, const char *mcast_ip)
{
  memset(addr, 0, sizeof(*addr));
  addr->sin_family = AF_INET;
  addr->sin_addr.s_addr = inet_addr(mcast_ip);
  addr->sin_port = htons(port);
}

void macemu_mcast_tx_setup(int sockfd)
{
  /* Route multicast through loopback interface */
  struct in_addr iface;
  iface.s_addr = htonl(INADDR_LOOPBACK);
  setsockopt(sockfd, IPPROTO_IP, IP_MULTICAST_IF, &iface, sizeof(iface));

  /* Enable loopback delivery (default on, but be explicit) */
  int loop = 1;
  setsockopt(sockfd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));

  /* TTL = 1 for local use */
  int ttl = 1;
  setsockopt(sockfd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
}

int macemu_mcast_rx_socket(uint16_t port, const char *mcast_ip)
{
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0)
    return -1;

  /* Allow multiple processes to bind the same multicast port */
  int opt = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#ifdef SO_REUSEPORT
  setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
#endif

  /* Large receive buffer */
  int bufsize = 4 * 1024 * 1024;
  setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &bufsize, sizeof(bufsize));

  /* Bind to INADDR_ANY on the multicast port */
  struct sockaddr_in addr;
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    close(fd);
    return -1;
  }

  /* Join multicast group on loopback */
  struct ip_mreq mreq;
  mreq.imr_multiaddr.s_addr = inet_addr(mcast_ip);
  mreq.imr_interface.s_addr = htonl(INADDR_LOOPBACK);
  if (setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
    close(fd);
    return -1;
  }

  /* Non-blocking */
  int flags = fcntl(fd, F_GETFL, 0);
  fcntl(fd, F_SETFL, flags | O_NONBLOCK);

  return fd;
}
