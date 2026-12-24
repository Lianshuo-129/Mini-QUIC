/* 真 UDP 套接字演示：一次进程内开两个真实 UDP 套接字（127.0.0.1），
 * 用 select() 驱动同一个可靠传输实现，把一句话从客户端送到服务端。
 *
 * 用法：make udp  或  ./tools/udp_socket_demo
 */
#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200809L /* 为了 clock_gettime */
#endif

#include "reliable_transport.h"

#include <stdio.h>
#include <string.h>

#if defined(_WIN32)
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
typedef SOCKET sock_t;
#define SOCK_BAD INVALID_SOCKET
#define sock_close closesocket
static void sock_set_nonblocking(sock_t fd)
{
    u_long mode = 1;
    ioctlsocket(fd, FIONBIO, &mode);
}
static double mono_now(void)
{
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
}
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
typedef int sock_t;
#define SOCK_BAD (-1)
#define sock_close close
static void sock_set_nonblocking(sock_t fd)
{
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0)
        fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}
static double mono_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}
#endif

struct wire {
    sock_t fd;
    struct sockaddr_in peer;
    int has_peer;
};

static double wire_now(void *ctx)
{
    (void)ctx;
    return mono_now();
}

static void wire_send(void *ctx, const rudp_seg_t *seg)
{
    struct wire *w = (struct wire *)ctx;
    uint8_t buf[RUDP_HEADER_LEN + RUDP_MAX_PAYLOAD];
    size_t len = rudp_encode(seg, buf, sizeof(buf));

    if (len == 0 || !w->has_peer)
        return;
    sendto(w->fd, (const char *)buf, (int)len, 0,
           (struct sockaddr *)&w->peer, (int)sizeof(w->peer));
}

static sock_t make_sock(uint16_t port)
{
    sock_t fd;
    struct sockaddr_in addr;

    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd == SOCK_BAD)
        return SOCK_BAD;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        sock_close(fd);
        return SOCK_BAD;
    }
    return fd;
}

static void fill_addr(struct sockaddr_in *a, uint16_t port)
{
    memset(a, 0, sizeof(*a));
    a->sin_family = AF_INET;
    a->sin_port = htons(port);
    a->sin_addr.s_addr = htonl(INADDR_LOOPBACK);
}

static void drain(sock_t fd, rudp_conn_t *conn, int *bytes)
{
    uint8_t buf[2048];
    int n;

    /* 非阻塞语义：每次只取一个报文，避免 recvfrom 卡住 */
    n = (int)recvfrom(fd, (char *)buf, sizeof(buf), 0, NULL, NULL);
    if (n <= 0)
        return;
    *bytes += n;
    rudp_on_bytes(conn, buf, (uint32_t)n);
}

int main(void)
{
    struct wire srv_wire, cli_wire;
    rudp_conn_t srv, cli;
    uint8_t rx[512];
    const char *msg = "408 网络编程：UDP 之上照样能可靠传输。";
    uint32_t msglen = (uint32_t)strlen(msg);
    uint32_t got = 0;
    double t_end = 20.0;
    int sent = 0, bytes = 0, ok = 0;

#if defined(_WIN32)
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("WSAStartup 失败\n");
        return 1;
    }
#endif

    memset(&srv_wire, 0, sizeof(srv_wire));
    memset(&cli_wire, 0, sizeof(cli_wire));
    setvbuf(stdout, NULL, _IOLBF, 0); /* 行缓冲，避免漏掉日志 */
    srv_wire.fd = make_sock(19000);
    cli_wire.fd = make_sock(19001);
    if (srv_wire.fd == SOCK_BAD || cli_wire.fd == SOCK_BAD) {
        printf("套接字创建失败（端口 19000/19001 可能被占用）\n");
        return 1;
    }
    sock_set_nonblocking(srv_wire.fd);
    sock_set_nonblocking(cli_wire.fd);
    fill_addr(&srv_wire.peer, 19001); /* 服务端发往客户端 */
    fill_addr(&cli_wire.peer, 19000); /* 客户端发往服务端 */
    srv_wire.has_peer = 1;
    cli_wire.has_peer = 1;

    rudp_conn_init(&srv, 19000, 19001, 5000, 1); /* 被动打开 */
    rudp_conn_init(&cli, 19001, 19000, 1000, 0); /* 主动打开 */
    rudp_conn_set_buffers(&srv, 60000, 500, 1, 64);
    rudp_conn_set_buffers(&cli, 60000, 500, 1, 64);
    srv.now = wire_now;
    srv.send_seg = wire_send;
    srv.ctx = &srv_wire;
    cli.now = wire_now;
    cli.send_seg = wire_send;
    cli.ctx = &cli_wire;

    printf("真实 UDP 回环演示（127.0.0.1:19000 <-> 19001）\n");
    rudp_connect(&cli);

    {
        double t0 = mono_now();
        while (mono_now() - t0 < t_end) {
            fd_set rfds;
            struct timeval tv;
            sock_t maxfd;
            int rc;

            FD_ZERO(&rfds);
            FD_SET(srv_wire.fd, &rfds);
            FD_SET(cli_wire.fd, &rfds);
#if defined(_WIN32)
            maxfd = 0;
#else
            maxfd = srv_wire.fd > cli_wire.fd ? srv_wire.fd : cli_wire.fd;
#endif
            tv.tv_sec = 0;
            tv.tv_usec = 2000; /* 2ms 一个 tick，驱动重传定时器 */
            rc = select((int)maxfd + 1, &rfds, NULL, NULL, &tv);
            if (rc > 0) {
                if (FD_ISSET(srv_wire.fd, &rfds))
                    drain(srv_wire.fd, &srv, &bytes);
                if (FD_ISSET(cli_wire.fd, &rfds))
                    drain(cli_wire.fd, &cli, &bytes);
            }
            rudp_on_timer(&srv);
            rudp_on_timer(&cli);

            if (!sent && cli.state == RUDP_ESTABLISHED && srv.state == RUDP_ESTABLISHED) {
                printf("三次握手完成（%s / %s），开始传数据\n",
                       rudp_state_name(cli.state), rudp_state_name(srv.state));
                rudp_send(&cli, msg, msglen);
                sent = 1;
            }
            if (sent && srv.rx_len >= msglen) {
                got = rudp_read(&srv, rx, sizeof(rx));
                rx[got < sizeof(rx) ? got : sizeof(rx) - 1] = '\0';
                ok = (got == msglen && memcmp(rx, msg, msglen) == 0);
                break;
            }
            if (cli.state == RUDP_CLOSED && srv.state == RUDP_CLOSED)
                break;
        }
    }

    printf("收到 %u 字节：%s\n", got, (char *)rx);
    printf("内容一致：%s\n", ok ? "是" : "否");
    printf("客户端：发 %u 段，重传 %u 次，超时 %u 次，SRTT=%.4fs，RTO=%.4fs\n",
           cli.stats.sent_segments, cli.stats.retransmissions, cli.stats.timeouts,
           cli.srtt, cli.rto);
    printf("服务端：收 %u 段，乱序缓存 %u 次，校验和错 %u 次\n",
           srv.stats.recv_segments, srv.stats.ooo_buffered, srv.stats.bad_segments);

    rudp_close(&cli);
    {
        double t0 = mono_now();
        while (mono_now() - t0 < 2.0) {
            rudp_on_timer(&srv);
            rudp_on_timer(&cli);
            drain(srv_wire.fd, &srv, &bytes);
            drain(cli_wire.fd, &cli, &bytes);
            if (srv.state == RUDP_CLOSE_WAIT)
                rudp_close(&srv);
            if (cli.state == RUDP_CLOSED && srv.state == RUDP_CLOSED)
                break;
        }
    }
    printf("挥手后状态：客户端 %s，服务端 %s\n",
           rudp_state_name(cli.state), rudp_state_name(srv.state));

    sock_close(srv_wire.fd);
    sock_close(cli_wire.fd);
#if defined(_WIN32)
    WSACleanup();
#endif
    return ok ? 0 : 1;
}