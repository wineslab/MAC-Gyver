/*
 * libmgen_bind: LD_PRELOAD shim that auto-bind()s every UDP socket to
 * $MGEN_BIND_IP (port 0 = ephemeral) right after socket() creation.
 *
 * Why:
 *   mgen 5.02 has no built-in option to bind a unicast UDP sender to a
 *   specific source IP. Its `SRC` event keyword takes a port only, and
 *   `INTERFACE` is documented for multicast egress. Without a proper
 *   bind(), the kernel picks the source IP from the chosen egress
 *   interface (usually eth0), so packets bypass the per-UE policy
 *   routing rule (`ip rule from <UE_IP> table <N>`) and never traverse
 *   the macemu radio simulation.
 *
 *   By forcing bind() to <UE_IP> in socket() *before* mgen's first
 *   sendto(), the kernel's policy rule fires and the packet egresses
 *   via the UE's `oaitun_ueN`.
 *
 * Build:
 *   gcc -shared -fPIC -O2 -o libmgen_bind.so mgen_bind.c -ldl
 *
 * Use:
 *   MGEN_BIND_IP=12.1.1.2 LD_PRELOAD=$PWD/libmgen_bind.so \
 *     mgen ipv4 input flow.mgn output flow.log
 *
 * Notes:
 *   - We also intercept bind() so mgen's subsequent bind() (typically to
 *     specify a source port) returns success without re-binding (would
 *     otherwise fail with EINVAL on an already-bound socket). We discard
 *     mgen's port preference; for throughput measurement the source port
 *     doesn't matter.
 */

#define _GNU_SOURCE
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

static int (*orig_socket)(int, int, int) = NULL;
static int (*orig_bind)(int, const struct sockaddr *, socklen_t) = NULL;

/* Track which fds we pre-bound so we can swallow mgen's later bind(). */
#define MAX_FD 65536
static unsigned char prebound[MAX_FD] = {0};

static void ensure_resolved(void)
{
  if (!orig_socket) orig_socket = dlsym(RTLD_NEXT, "socket");
  if (!orig_bind)   orig_bind   = dlsym(RTLD_NEXT, "bind");
}

static int prebind_inet4(int fd, const char *ip)
{
  struct sockaddr_in sa = {0};
  sa.sin_family = AF_INET;
  sa.sin_port = 0;
  if (inet_pton(AF_INET, ip, &sa.sin_addr) != 1) return -1;
  return orig_bind(fd, (const struct sockaddr *)&sa, sizeof(sa));
}

static int prebind_inet6(int fd, const char *ip)
{
  /* Bind to IPv4-mapped IPv6 ::ffff:<ip> so dual-stack sockets behave. */
  struct sockaddr_in6 sa6 = {0};
  sa6.sin6_family = AF_INET6;
  sa6.sin6_port = 0;
  sa6.sin6_addr.s6_addr[10] = 0xff;
  sa6.sin6_addr.s6_addr[11] = 0xff;
  if (inet_pton(AF_INET, ip, &sa6.sin6_addr.s6_addr[12]) != 1) return -1;
  return orig_bind(fd, (const struct sockaddr *)&sa6, sizeof(sa6));
}

int socket(int domain, int type, int protocol)
{
  ensure_resolved();
  int fd = orig_socket(domain, type, protocol);
  if (fd < 0) return fd;

  const char *bind_ip = getenv("MGEN_BIND_IP");
  if (!bind_ip || !*bind_ip) return fd;
  if (type != SOCK_DGRAM) return fd;

  int rc = -1;
  if (domain == AF_INET)       rc = prebind_inet4(fd, bind_ip);
  else if (domain == AF_INET6) rc = prebind_inet6(fd, bind_ip);

  if (rc == 0 && fd < MAX_FD) {
    prebound[fd] = 1;
    fprintf(stderr, "[mgen_bind] fd=%d auto-bound to %s (domain=%d)\n",
            fd, bind_ip, domain);
  } else if (rc != 0) {
    fprintf(stderr, "[mgen_bind] fd=%d pre-bind to %s FAILED: %s\n",
            fd, bind_ip, strerror(errno));
  }
  return fd;
}

int bind(int fd, const struct sockaddr *addr, socklen_t len)
{
  ensure_resolved();
  const char *bind_ip = getenv("MGEN_BIND_IP");
  if (!bind_ip || !*bind_ip || fd < 0 || fd >= MAX_FD || !prebound[fd])
    return orig_bind(fd, addr, len);
  /* We already bound this fd; swallow mgen's bind to avoid EINVAL.
   * mgen's port preference is discarded (doesn't matter for our use). */
  return 0;
}
