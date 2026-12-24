/* 自动化测试：报文 / 拥塞控制 / 408 计算题 / 状态机 / 丢包传输 / 流量控制。
 *
 * 用法：make test  或  ./tests/test_reliable_transport
 * 全部用标准 C，不依赖任何测试框架，Linux 与 Windows 都能跑。
 */
#include "reliable_transport.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        if (cond) {                                                           \
            g_pass++;                                                         \
        } else {                                                              \
            g_fail++;                                                         \
            printf("  [FAIL] %s  (%s:%d)\n", (msg), __FILE__, __LINE__);       \
        }                                                                     \
    } while (0)

static double dabs(double v)
{
    return v < 0 ? -v : v;
}

static void fill_payload(uint8_t *p, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n; i++)
        p[i] = (uint8_t)((i * 7u + 3u) & 0xFFu);
}

/* ---------------- 报文 ---------------- */
static void test_packet(void)
{
    rudp_seg_t seg, back;
    uint8_t buf[RUDP_HEADER_LEN + RUDP_MAX_PAYLOAD];
    size_t len;
    uint8_t bad[64];

    printf("[packet]\n");

    /* 校验和自检：带上正确校验和后整包再算一次必为 0 */
    memset(&seg, 0, sizeof(seg));
    seg.sport = 1234;
    seg.dport = 5678;
    seg.seq = 1;
    seg.ack = 2;
    seg.flags = RUDP_ACK;
    seg.window = 100;
    seg.len = 9;
    memcpy(seg.payload, "hello 408", 9);
    len = rudp_encode(&seg, buf, sizeof(buf));
    CHECK(len == RUDP_HEADER_LEN + 9, "编码长度 = 20 + 载荷");
    CHECK(rudp_checksum(buf, len) == 0, "校验和自检为 0");

    /* 教材同款校验和数值 */
    bad[0] = 0x00; bad[1] = 0x01; bad[2] = 0xF2; bad[3] = 0x03;
    CHECK(rudp_checksum(bad, 4) == 0x0DFB, "校验和 = 0x0DFB");
    CHECK(rudp_checksum(bad, 0) == 0xFFFF, "空数据校验和 = 0xFFFF");

    /* 往返编解码 */
    CHECK(rudp_decode(buf, len, &back) == 0, "解码成功");
    CHECK(back.sport == 1234 && back.dport == 5678, "端口还原");
    CHECK(back.seq == 1 && back.ack == 2, "序号/确认号还原");
    CHECK(back.flags == RUDP_ACK && back.window == 100, "标志位/窗口还原");
    CHECK(back.len == 9 && memcmp(back.payload, "hello 408", 9) == 0, "载荷还原");

    /* 改一个字节 → 校验和必须拦住 */
    buf[8] ^= 0xFF;
    CHECK(rudp_decode(buf, len, &back) != 0, "比特翻转的报文被丢弃");
    buf[8] ^= 0xFF;

    /* 长度不足 */
    CHECK(rudp_decode(buf, 10, &back) != 0, "截断报文被丢弃");

    /* 标志位字符串 */
    {
        char names[64];
        rudp_flags_str(RUDP_SYN | RUDP_ACK, names, sizeof(names));
        CHECK(strcmp(names, "ACK|SYN") == 0, "标志位打印");
    }
}

/* ---------------- 拥塞控制 ---------------- */
static int cc_rounds(rudp_cc_t *cc, int rounds, int *out, int cap)
{
    int i, j, n = 0;

    for (i = 0; i < rounds; i++) {
        int segs = (int)(cc->cwnd / (double)cc->mss + 0.5);
        if (n < cap)
            out[n++] = segs;
        for (j = 0; j < segs; j++)
            rudp_cc_on_new_ack(cc, cc->mss, 0.0);
    }
    return n;
}

static void test_congestion(void)
{
    rudp_cc_t cc;
    int seq[16], n;

    printf("[congestion]\n");

    /* 慢启动：每 RTT 翻倍 */
    rudp_cc_init(&cc, 1000, 1, 64);
    n = cc_rounds(&cc, 5, seq, 16);
    CHECK(n == 5 && seq[0] == 1 && seq[1] == 2 && seq[2] == 4 && seq[3] == 8 && seq[4] == 16,
          "慢启动 1,2,4,8,16");

    /* 到达 ssthresh 后转入拥塞避免 */
    rudp_cc_init(&cc, 1000, 1, 8);
    n = cc_rounds(&cc, 4, seq, 16);
    CHECK(n == 4 && seq[3] == 8, "慢启动到 ssthresh=8");
    CHECK(cc.phase == RUDP_CC_CONG_AVOID, "转入拥塞避免");

    /* 拥塞避免：每 RTT +1 MSS */
    rudp_cc_init(&cc, 1000, 8, 8);
    n = cc_rounds(&cc, 5, seq, 16);
    CHECK(n == 5 && seq[0] == 8 && seq[1] == 9 && seq[2] == 10 && seq[3] == 11 && seq[4] == 12,
          "拥塞避免 8,9,10,11,12");

    /* 超时：ssthresh 减半，cwnd 归 1 */
    rudp_cc_init(&cc, 1000, 12, 100);
    rudp_cc_on_timeout(&cc, 0.0);
    CHECK((int)(cc.cwnd / cc.mss) == 1, "超时后 cwnd = 1 MSS");
    CHECK((int)(cc.ssthresh / cc.mss) == 6, "超时后 ssthresh = 6 MSS");
    CHECK(cc.phase == RUDP_CC_SLOW_START, "超时后回到慢启动");

    /* ssthresh 下限 2 MSS */
    rudp_cc_init(&cc, 1000, 1, 100);
    rudp_cc_on_timeout(&cc, 0.0);
    CHECK((int)(cc.ssthresh / cc.mss) == 2, "ssthresh 下限 2 MSS");

    /* 3 个重复 ACK → 快重传 */
    rudp_cc_init(&cc, 1000, 12, 100);
    CHECK(rudp_cc_on_dup_ack(&cc, 0.0) == 0, "第 1 个重复 ACK 不重传");
    CHECK(rudp_cc_on_dup_ack(&cc, 0.0) == 0, "第 2 个重复 ACK 不重传");
    CHECK(rudp_cc_on_dup_ack(&cc, 0.0) == 1, "第 3 个重复 ACK 触发快重传");
    CHECK((int)(cc.ssthresh / cc.mss) == 6, "快重传 ssthresh = 6 MSS");
    CHECK((int)(cc.cwnd / cc.mss) == 9, "快重传 cwnd = ssthresh + 3 MSS = 9");
    CHECK(cc.phase == RUDP_CC_FAST_RECOVERY, "进入快恢复");
    CHECK(rudp_cc_on_dup_ack(&cc, 0.0) == 0, "第 4 个重复 ACK 只膨胀窗口");
    CHECK((int)(cc.cwnd / cc.mss) == 10, "快恢复窗口膨胀到 10 MSS");
    rudp_cc_on_new_ack(&cc, 1000, 0.0);
    CHECK((int)(cc.cwnd / cc.mss) == 6, "收到新 ACK 后收缩到 ssthresh");
    CHECK(cc.phase == RUDP_CC_CONG_AVOID, "快恢复结束转入拥塞避免");

    /* 发送窗口 = min(cwnd, rwnd) */
    rudp_cc_init(&cc, 500, 10, 64);
    CHECK(rudp_cc_window(&cc, 1000) == 1000, "接收窗口更小时取 rwnd");
    CHECK(rudp_cc_window(&cc, 99999) == 5000, "拥塞窗口更小时取 cwnd");
}

/* ---------------- 408 经典计算题 ---------------- */
static void test_exam_style(void)
{
    rudp_cc_t cc;
    int seq[16], n, i;

    printf("[exam-408]\n");

    /* 题：MSS=1KB，初始 ssthresh=8，cwnd=1，cwnd 涨到 12 时超时。
     * 期望：1,2,4,8,9,10,11 → 第 12 个 RTT 开始时 cwnd=12 发生超时
     *       → ssthresh=6，cwnd=1 → 再 1,2,4,6,7,8 */
    rudp_cc_init(&cc, 1000, 1, 8);
    n = cc_rounds(&cc, 7, seq, 16);
    CHECK(n == 7 && seq[0] == 1 && seq[1] == 2 && seq[2] == 4 && seq[3] == 8 &&
          seq[4] == 9 && seq[5] == 10 && seq[6] == 11, "慢启动→拥塞避免序列 1,2,4,8,9,10,11");
    CHECK((int)(cc.cwnd / cc.mss + 0.5) == 12, "第 8 个 RTT 开始时 cwnd = 12");

    rudp_cc_on_timeout(&cc, 0.0);
    CHECK((int)(cc.cwnd / cc.mss) == 1 && (int)(cc.ssthresh / cc.mss) == 6,
          "超时 → cwnd=1, ssthresh=6");

    n = cc_rounds(&cc, 6, seq, 16);
    CHECK(n == 6 && seq[0] == 1 && seq[1] == 2 && seq[2] == 4 &&
          seq[3] == 6 && seq[4] == 7 && seq[5] == 8, "重新慢启动→拥塞避免 1,2,4,6,7,8");

    /* 快重传后的窗口变化：cwnd=12 → 9 → 6 → 7,8,9... */
    rudp_cc_init(&cc, 1000, 12, 100);
    for (i = 0; i < 3; i++)
        rudp_cc_on_dup_ack(&cc, 0.0);
    CHECK((int)(cc.cwnd / cc.mss) == 9 && (int)(cc.ssthresh / cc.mss) == 6,
          "3 个重复 ACK → cwnd=9, ssthresh=6");
    rudp_cc_on_new_ack(&cc, 1000, 0.0);
    n = cc_rounds(&cc, 4, seq, 16);
    CHECK(n == 4 && seq[0] == 6 && seq[1] == 7 && seq[2] == 8 && seq[3] == 9,
          "恢复后 6,7,8,9");
}

/* ---------------- 状态机 ---------------- */
static int cond_close_wait_pair(void *ud)
{
    rudp_lab_t *lab = (rudp_lab_t *)ud;
    return lab->server->state == RUDP_CLOSE_WAIT && lab->client->state == RUDP_FIN_WAIT_2;
}

static int cond_both_closed(void *ud)
{
    rudp_lab_t *lab = (rudp_lab_t *)ud;
    return lab->client->state == RUDP_CLOSED && lab->server->state == RUDP_CLOSED;
}

static void test_state_machine(void)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    double t0;

    printf("[state-machine]\n");

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.01;
    cfg.seed = 1;

    lab = rudp_lab_new(&cfg, 500, 60000, 1, 64);
    CHECK(lab != NULL, "实验台创建成功");
    if (!lab)
        return;

    /* 三次握手 */
    CHECK(rudp_lab_handshake(lab) == 1, "三次握手完成");
    CHECK(lab->client->nstates == 3, "客户端状态 3 个");
    CHECK(lab->client->states[0].state == RUDP_CLOSED &&
          lab->client->states[1].state == RUDP_SYN_SENT &&
          lab->client->states[2].state == RUDP_ESTABLISHED, "客户端 CLOSED→SYN_SENT→ESTABLISHED");
    CHECK(lab->server->nstates == 3 &&
          lab->server->states[0].state == RUDP_LISTEN &&
          lab->server->states[1].state == RUDP_SYN_RCVD &&
          lab->server->states[2].state == RUDP_ESTABLISHED, "服务端 LISTEN→SYN_RCVD→ESTABLISHED");
    CHECK(dabs(lab->sim->now - 0.03) < 1e-6, "握手耗时 1.5 RTT = 0.03s");
    CHECK(lab->client->snd_una == lab->client->iss + 1, "SYN 占 1 个序号");
    CHECK(lab->client->rcv_nxt == lab->server->iss + 1, "客户端 rcv_nxt 正确");
    CHECK(lab->server->rcv_nxt == lab->client->iss + 1, "服务端 rcv_nxt 正确");

    /* 四次挥手 */
    rudp_close(lab->client);
    rudp_sim_run(lab->sim, cond_close_wait_pair, lab, 3.0);
    CHECK(lab->client->state == RUDP_FIN_WAIT_2, "客户端 FIN_WAIT_2");
    CHECK(lab->server->state == RUDP_CLOSE_WAIT, "服务端 CLOSE_WAIT");

    rudp_close(lab->server);
    CHECK(rudp_sim_run(lab->sim, cond_both_closed, lab, 6.0) == 1, "双方最终 CLOSED");

    {
        int i, saw_tw = 0, saw_la = 0;
        for (i = 0; i < lab->client->nstates; i++)
            if (lab->client->states[i].state == RUDP_TIME_WAIT) {
                t0 = lab->client->states[i].t;
                saw_tw = 1;
            }
        for (i = 0; i < lab->server->nstates; i++)
            if (lab->server->states[i].state == RUDP_LAST_ACK)
                saw_la = 1;
        CHECK(saw_tw, "客户端经过 TIME_WAIT");
        CHECK(saw_la, "服务端经过 LAST_ACK");
        if (saw_tw)
            CHECK(lab->sim->now - t0 >= 2.0 * lab->client->msl - 1e-9, "TIME_WAIT 持续 2MSL");
    }

    rudp_lab_free(lab);
}

/* ---------------- 传输可靠性 ---------------- */
static void test_lossless(void)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    uint8_t *payload;
    uint32_t len = 20 * 1024;

    printf("[lossless]\n");

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.01;
    cfg.seed = 2;

    payload = (uint8_t *)malloc(len);
    fill_payload(payload, len);

    lab = rudp_lab_new(&cfg, 500, 60000, 1, 64);
    CHECK(rudp_lab_transfer(lab, payload, len, 0) == 1, "20KB 无丢包传输完成");
    CHECK(lab->server->rx_len == len, "接收字节数一致");
    CHECK(memcmp(lab->server->rx, payload, len) == 0, "内容一字节不差");
    CHECK(lab->sim->stats.lost == 0, "链路上没有丢包");
    CHECK(lab->client->stats.retransmissions == 0, "没有重传");
    CHECK(lab->client->snd_nxt - lab->client->iss - 1 == len, "序号按字节推进");

    rudp_lab_free(lab);
    free(payload);
}

static void test_lossy(void)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    uint8_t *payload;
    uint32_t len = 10 * 1024;

    printf("[lossy]\n");

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.01;
    cfg.loss = 0.3;
    cfg.seed = 7;

    payload = (uint8_t *)malloc(len);
    fill_payload(payload, len);

    lab = rudp_lab_new(&cfg, 500, 60000, 1, 64);
    CHECK(rudp_lab_transfer(lab, payload, len, 0) == 1, "30% 丢包下仍完成传输");
    CHECK(lab->server->rx_len == len && memcmp(lab->server->rx, payload, len) == 0,
          "30% 丢包下数据完整且有序");
    CHECK(lab->sim->stats.lost > 0, "确实发生了丢包");
    CHECK(lab->client->stats.retransmissions > 0, "确实触发了重传");
    CHECK(lab->client->rto >= lab->client->rto_min && lab->client->rto <= lab->client->rto_max,
          "RTO 在合理区间");

    rudp_lab_free(lab);
    free(payload);
}

static void test_impaired(void)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    uint8_t *payload;
    uint32_t len = 8 * 1024;

    printf("[impaired]\n");

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.01;
    cfg.loss = 0.1;
    cfg.reorder = 0.15;
    cfg.duplicate = 0.1;
    cfg.bitflip = 0.05;
    cfg.seed = 3;

    payload = (uint8_t *)malloc(len);
    fill_payload(payload, len);

    lab = rudp_lab_new(&cfg, 500, 60000, 1, 64);
    CHECK(rudp_lab_transfer(lab, payload, len, 0) == 1, "丢包+乱序+重复+比特翻转下完成传输");
    CHECK(lab->server->rx_len == len && memcmp(lab->server->rx, payload, len) == 0,
          "受损链路下数据完整且有序");
    CHECK(lab->sim->stats.checksum_errors > 0, "校验和真的拦下了坏包");
    CHECK(lab->sim->stats.duplicated > 0, "出现过重复报文");
    CHECK(lab->sim->stats.reordered > 0, "出现过乱序到达");

    rudp_lab_free(lab);
    free(payload);
}

static void test_out_of_order_buffer(void)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    uint8_t *payload;
    uint32_t len = 4 * 1024;

    printf("[out-of-order]\n");

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.01;
    cfg.reorder = 0.5;
    cfg.seed = 11;

    payload = (uint8_t *)malloc(len);
    fill_payload(payload, len);

    lab = rudp_lab_new(&cfg, 500, 60000, 1, 64);
    CHECK(rudp_lab_transfer(lab, payload, len, 0) == 1, "强烈乱序下完成传输");
    CHECK(memcmp(lab->server->rx, payload, len) == 0, "乱序缓存重组正确");
    CHECK(lab->server->stats.ooo_buffered > 0, "接收端确实用了乱序缓存");

    rudp_lab_free(lab);
    free(payload);
}

/* ---------------- 流量控制 ---------------- */
static void test_flow_control(void)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    uint8_t *payload, *recv, buf[512];
    uint32_t len = 10 * 1024, got = 0, n;
    int guard = 0;

    printf("[flow-control]\n");

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.005;
    cfg.seed = 5;

    payload = (uint8_t *)malloc(len);
    recv = (uint8_t *)malloc(len);
    fill_payload(payload, len);

    lab = rudp_lab_new(&cfg, 500, 2000, 1, 64);
    CHECK(rudp_lab_handshake(lab) == 1, "握手完成");
    CHECK(rudp_send(lab->client, payload, len) == 0, "放入发送缓存");

    /* 应用层不读数据 → 接收窗口耗尽，发送方必须停下 */
    rudp_sim_run(lab->sim, NULL, NULL, 2.0);
    CHECK(lab->server->rx_len <= 2000, "接收缓存不超过窗口容量");
    CHECK(lab->client->snd_nxt - lab->client->snd_una <= 2000, "在途字节不超过 rwnd");
    CHECK(lab->server->rx_len < len, "窗口耗尽后传输被挡住");

    /* 应用层边读边收 → 窗口重新打开，传输继续直到完成 */
    while (got < len && guard++ < 400) {
        n = rudp_read(lab->server, buf, sizeof(buf));
        if (n > 0) {
            memcpy(recv + got, buf, n);
            got += n;
        }
        rudp_sim_run(lab->sim, NULL, NULL, lab->sim->now + 1.0);
    }
    CHECK(got == len, "读取后传输最终完成");
    CHECK(memcmp(recv, payload, len) == 0, "边读边收数据完整有序");

    rudp_lab_free(lab);
    free(payload);
    free(recv);
}

/* ---------------- 超时重传（确定性） ---------------- */
struct stub_ctx {
    double t;
    int sends;
};

static double stub_now(void *ctx)
{
    return ((struct stub_ctx *)ctx)->t;
}

static void stub_send(void *ctx, const rudp_seg_t *seg)
{
    (void)seg;
    ((struct stub_ctx *)ctx)->sends++;
}

static void test_timeout(void)
{
    rudp_conn_t c;
    struct stub_ctx st;
    uint8_t data[2000];

    printf("[timeout]\n");

    memset(&st, 0, sizeof(st));
    rudp_conn_init(&c, 10001, 9000, 1000, 0);
    c.now = stub_now;
    c.send_seg = stub_send;
    c.ctx = &st;
    rudp_conn_set_buffers(&c, 60000, 500, 8, 64);

    /* 跳过握手，直接摆成已建立状态，便于观察纯超时行为 */
    c.state = RUDP_ESTABLISHED;
    c.snd_una = c.iss + 1;
    c.snd_nxt = c.iss + 1;
    c.rcv_nxt = 5001;

    fill_payload(data, sizeof(data));
    CHECK(rudp_send(&c, data, sizeof(data)) == 0, "放入发送缓存");
    CHECK(st.sends == 4, "cwnd=8 MSS 时一次发出了 4 个 500 字节段");

    st.t = 0.5; /* 超过 RTO(0.2s) */
    rudp_on_timer(&c);
    CHECK(c.stats.timeouts == 1, "统计到 1 次超时");
    CHECK(c.cc.timeouts == 1 && c.cc.nsamples > 1, "拥塞控制记录到超时");
    CHECK((int)(c.cc.cwnd / c.cc.mss) == 1, "超时后 cwnd 回到 1 MSS");
    CHECK((int)(c.cc.ssthresh / c.cc.mss) == 4, "超时后 ssthresh = 4 MSS");
    CHECK(c.stats.retransmissions == 1, "重传了最老的段");
    CHECK(c.rto > 0.2, "RTO 指数退避");
    CHECK(c.snd_una == 1001, "snd_una 未推进，等待确认");
}

/* ---------------- 坏包计数 ---------------- */
static void test_bad_bytes(void)
{
    rudp_conn_t c;
    uint8_t buf[64];

    printf("[bad-bytes]\n");
    rudp_conn_init(&c, 10001, 9000, 1000, 0);
    memset(buf, 0, sizeof(buf));
    rudp_on_bytes(&c, buf, sizeof(buf));
    CHECK(c.stats.bad_segments == 1, "非法报文计入 bad_segments");
}

int main(void)
{
    printf("计算机网络：UDP 之上的可靠传输 —— 自动化测试\n");
    test_packet();
    test_congestion();
    test_exam_style();
    test_state_machine();
    test_lossless();
    test_lossy();
    test_impaired();
    test_out_of_order_buffer();
    test_flow_control();
    test_timeout();
    test_bad_bytes();

    printf("====================\n通过 %d 项，失败 %d 项\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}