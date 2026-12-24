/* 计算机网络课程项目：UDP 之上的可靠传输（408 方向，C 语言实现）
 *
 * 设计原则：所有与 408 考点相关的机制（首部字段、校验和、序号/ACK、
 * 滑动窗口、超时重传、RTT 估计、Reno 拥塞控制、三次握手/四次挥手）
 * 全部放在纯逻辑层，不依赖任何操作系统 API，因此可以用 MSVC / gcc
 * 直接编译做单元测试；只有 tools/udp_socket_demo.c 依赖真实 UDP 套接字。
 */
#ifndef RELIABLE_TRANSPORT_H
#define RELIABLE_TRANSPORT_H

#if defined(_MSC_VER)
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#endif

#include <stddef.h>
#include <stdint.h>

/* ---------------- 常量 ---------------- */
#define RUDP_HEADER_LEN   20      /* 固定首部长度，与 TCP 相同 */
#define RUDP_MAX_PAYLOAD  1000    /* 单个报文最大数据量（>= 任意 MSS） */
#define RUDP_TX_CAP       65536   /* 发送缓存容量 */
#define RUDP_RX_CAP       65536   /* 接收缓存容量 */
#define RUDP_MAX_SENT     256     /* 未确认段表容量 */
#define RUDP_MAX_OOO      64      /* 乱序缓存槽位数 */
#define RUDP_MAX_SAMPLES  4096    /* 拥塞窗口采样上限 */
#define RUDP_SIM_EVENTS   4096    /* 虚拟链路事件队列上限 */
#define RUDP_MAX_ENDPOINTS 4
#define RUDP_MAX_STATES   64

/* 标志位，取值与 TCP 首部完全一致 */
#define RUDP_FIN 0x01
#define RUDP_SYN 0x02
#define RUDP_RST 0x04
#define RUDP_PSH 0x08
#define RUDP_ACK 0x10
#define RUDP_URG 0x20

/* ---------------- 报文首部 ---------------- */
typedef struct {
    uint16_t sport;      /* 源端口 */
    uint16_t dport;      /* 目的端口 */
    uint32_t seq;        /* 序号（按字节编号） */
    uint32_t ack;        /* 确认号（期望收到的下一个字节序号） */
    uint8_t  flags;      /* FIN/SYN/RST/PSH/ACK/URG */
    uint8_t  data_off;   /* 数据偏移，单位 4 字节，固定 RUDP_HEADER_LEN/4 */
    uint16_t window;     /* 接收窗口（流量控制） */
    uint16_t checksum;   /* 16 位反码和校验和 */
    uint16_t urg;        /* 紧急指针 */
    uint16_t len;        /* 载荷长度（不在首部中传输，由总长推出） */
    uint8_t  payload[RUDP_MAX_PAYLOAD];
} rudp_seg_t;

uint16_t rudp_checksum(const uint8_t *data, size_t len);
size_t   rudp_encode(const rudp_seg_t *seg, uint8_t *out, size_t cap);
int      rudp_decode(const uint8_t *buf, size_t len, rudp_seg_t *out);
const char *rudp_flags_str(uint8_t flags, char *buf, size_t cap);

/* ---------------- 拥塞控制（Reno） ---------------- */
typedef enum {
    RUDP_CC_SLOW_START = 0,   /* 慢启动 */
    RUDP_CC_CONG_AVOID = 1,   /* 拥塞避免 */
    RUDP_CC_FAST_RECOVERY = 2 /* 快恢复 */
} rudp_cc_phase_t;

#define RUDP_CC_EV_ACK     0
#define RUDP_CC_EV_DUP     1
#define RUDP_CC_EV_TIMEOUT 2
#define RUDP_CC_EV_PHASE   3

typedef struct {
    double  t;         /* 发生的虚拟时刻 */
    double  cwnd;      /* 字节 */
    double  ssthresh;  /* 字节 */
    uint8_t phase;
    uint8_t event;
} rudp_cc_sample_t;

typedef struct {
    uint32_t mss;
    double   cwnd;
    double   ssthresh;
    rudp_cc_phase_t phase;
    int      dup_acks;
    int      timeouts;
    int      fast_retransmits;
    rudp_cc_sample_t samples[RUDP_MAX_SAMPLES];
    int      nsamples;
} rudp_cc_t;

void     rudp_cc_init(rudp_cc_t *cc, uint32_t mss, uint32_t init_cwnd_segs, uint32_t ssthresh_segs);
void     rudp_cc_on_new_ack(rudp_cc_t *cc, uint32_t acked_bytes, double now);
int      rudp_cc_on_dup_ack(rudp_cc_t *cc, double now);
void     rudp_cc_on_timeout(rudp_cc_t *cc, double now);
uint32_t rudp_cc_window(const rudp_cc_t *cc, uint32_t peer_window);
const char *rudp_cc_phase_name(int phase);

/* ---------------- 连接状态机 ---------------- */
typedef enum {
    RUDP_CLOSED = 0,
    RUDP_LISTEN,
    RUDP_SYN_SENT,
    RUDP_SYN_RCVD,
    RUDP_ESTABLISHED,
    RUDP_FIN_WAIT_1,
    RUDP_FIN_WAIT_2,
    RUDP_CLOSING,
    RUDP_CLOSE_WAIT,
    RUDP_LAST_ACK,
    RUDP_TIME_WAIT
} rudp_state_t;

const char *rudp_state_name(rudp_state_t s);

/* 每发一个段就登记一条，ACK 推进时整段删除 */
typedef struct {
    uint32_t seq;
    uint32_t len;
    double   sent_at;
    uint8_t  kind;          /* 0=SYN 1=数据 2=FIN */
    uint8_t  retransmitted; /* Karn 算法：重传过的段不参与 RTT 采样 */
} rudp_sent_t;

typedef struct {
    uint32_t seq;
    uint32_t len;
    uint8_t  data[RUDP_MAX_PAYLOAD];
} rudp_ooo_t;

typedef struct rudp_conn {
    /* 由模拟器或真实套接字层注入的两个回调 */
    double (*now)(void *ctx);
    void   (*send_seg)(void *ctx, const rudp_seg_t *seg);
    void    *ctx;

    uint16_t local_port;
    uint16_t remote_port;
    const char *name;
    rudp_state_t state;

    uint32_t iss;      /* 初始序号 */
    uint32_t snd_una;  /* 最早的未确认字节序号 */
    uint32_t snd_nxt;  /* 下一个要发送的字节序号 */
    uint32_t rcv_nxt;  /* 期望收到的下一个字节序号 */

    uint8_t  tx[RUDP_TX_CAP];  /* 发送缓存（线性，不回收，简化实现） */
    uint32_t tx_len;
    uint32_t tx_base;          /* tx[0] 对应的序号（= iss + 1） */
    rudp_sent_t sent[RUDP_MAX_SENT];
    int      nsent;
    uint32_t fin_seq;          /* FIN 占用的序号，未发 FIN 时为 0 */

    uint32_t rx_cap;           /* 接收缓存容量，决定通告窗口上限 */
    uint8_t  rx[RUDP_RX_CAP];  /* 已按序到达、等应用读取 */
    uint32_t rx_len;
    rudp_ooo_t ooo[RUDP_MAX_OOO];
    int      nooo;
    int      peer_fin;         /* 已收到对端 FIN */

    double   rto, rto_min, rto_max, srtt, rttvar, msl;
    int      timer_active;
    double   timer_anchor;
    double   time_wait_at;

    rudp_cc_t cc;
    uint32_t peer_window;
    int      dup_acks;

    uint32_t mss;

    struct {
        unsigned sent_segments, recv_segments, retransmissions, timeouts;
        unsigned dup_acks, ooo_buffered, rtt_samples, fast_retransmits, bad_segments;
    } stats;

    struct { double t; uint8_t state; } states[RUDP_MAX_STATES];
    int nstates;
} rudp_conn_t;

void     rudp_conn_init(rudp_conn_t *c, uint16_t lport, uint16_t rport, uint32_t iss, int passive);
void     rudp_conn_set_buffers(rudp_conn_t *c, uint32_t rx_cap, uint32_t mss,
                               uint32_t init_cwnd_segs, uint32_t ssthresh_segs);
void     rudp_connect(rudp_conn_t *c);
int      rudp_send(rudp_conn_t *c, const void *data, uint32_t len);
uint32_t rudp_read(rudp_conn_t *c, void *buf, uint32_t cap);
void     rudp_close(rudp_conn_t *c);
void     rudp_on_segment(rudp_conn_t *c, const rudp_seg_t *seg);
void     rudp_on_bytes(rudp_conn_t *c, const uint8_t *buf, uint32_t len);
void     rudp_on_timer(rudp_conn_t *c);

/* ---------------- 虚拟链路模拟器 ---------------- */
typedef struct {
    double   loss;       /* 丢包率 */
    double   reorder;    /* 乱序概率 */
    double   duplicate;  /* 重复概率 */
    double   bitflip;    /* 比特翻转概率（验证校验和） */
    double   delay;      /* 单程时延（秒） */
    double   jitter;     /* 时延抖动上界（秒） */
    uint32_t seed;       /* 随机种子，保证结果可复现 */
} rudp_link_cfg_t;

typedef struct {
    double   t;
    uint32_t order;
    uint16_t port;
    uint16_t len;
    uint8_t  data[RUDP_HEADER_LEN + RUDP_MAX_PAYLOAD];
} rudp_event_t;

typedef struct {
    rudp_link_cfg_t cfg;
    uint32_t rng;
    rudp_conn_t *endpoints[RUDP_MAX_ENDPOINTS];
    int      nendpoints;
    rudp_event_t events[RUDP_SIM_EVENTS];
    int      nevents;
    uint32_t order;
    double   now;
    struct { unsigned sent, lost, delivered, checksum_errors, duplicated, reordered; } stats;
} rudp_sim_t;

void rudp_sim_init(rudp_sim_t *sim, const rudp_link_cfg_t *cfg);
void rudp_sim_attach(rudp_sim_t *sim, rudp_conn_t *c);
int  rudp_sim_run(rudp_sim_t *sim, int (*until)(void *), void *ud, double max_time);

/* ---------------- 实验台（握手 + 传输 + 挥手） ---------------- */
struct rudp_lab {
    rudp_sim_t  *sim;
    rudp_conn_t *client;
    rudp_conn_t *server;
};
typedef struct rudp_lab rudp_lab_t;

rudp_lab_t *rudp_lab_new(const rudp_link_cfg_t *cfg, uint32_t mss, uint32_t rx_cap,
                         uint32_t init_cwnd_segs, uint32_t ssthresh_segs);
void        rudp_lab_free(rudp_lab_t *lab);
int         rudp_lab_handshake(rudp_lab_t *lab);
int         rudp_lab_transfer(rudp_lab_t *lab, const uint8_t *payload, uint32_t len, int close_after);

#endif /* RELIABLE_TRANSPORT_H */