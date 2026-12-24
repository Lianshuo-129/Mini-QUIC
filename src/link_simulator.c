/* 虚拟链路模拟器 + 实验台：单进程内用虚拟时钟驱动收发，可注入丢包/乱序/重复/比特翻转。
 *
 * 为什么不用真网卡：408 的机制题要的是"特定丢包下窗口怎么变"，虚拟时钟能
 * 精确复现，只要固定随机种子，任何机器跑出来结果完全一样。
 */
#include "reliable_transport.h"

#include <stdlib.h>
#include <string.h>

/* ---------------- 随机数（xorshift32，可复现） ---------------- */
static uint32_t rng_next(rudp_sim_t *sim)
{
    uint32_t x = sim->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    sim->rng = x;
    return x;
}

static double rng_unit(rudp_sim_t *sim)
{
    return (double)(rng_next(sim) >> 8) / 16777216.0; /* [0,1) */
}

/* ---------------- 连接回调 ---------------- */
static double sim_now_cb(void *ctx)
{
    return ((rudp_sim_t *)ctx)->now;
}

static void sim_send_cb(void *ctx, const rudp_seg_t *seg);

/* ---------------- 事件队列 ---------------- */
static void sim_push(rudp_sim_t *sim, double t, uint16_t port, const uint8_t *data, uint16_t len)
{
    rudp_event_t *e;
    if (sim->nevents >= RUDP_SIM_EVENTS)
        return; /* 队列满就丢弃，避免越界 */
    e = &sim->events[sim->nevents++];
    e->t = t;
    e->order = ++sim->order;
    e->port = port;
    e->len = len;
    memcpy(e->data, data, len);
}

static int sim_pop(rudp_sim_t *sim, rudp_event_t *out)
{
    int i, best = 0;

    if (sim->nevents <= 0)
        return 0;
    for (i = 1; i < sim->nevents; i++) {
        if (sim->events[i].t < sim->events[best].t ||
            (sim->events[i].t == sim->events[best].t &&
             sim->events[i].order < sim->events[best].order))
            best = i;
    }
    *out = sim->events[best];
    sim->events[best] = sim->events[sim->nevents - 1];
    sim->nevents--;
    return 1;
}

static int sim_earliest(rudp_sim_t *sim, double *out)
{
    int i;
    double best;

    if (sim->nevents <= 0)
        return 0;
    best = sim->events[0].t;
    for (i = 1; i < sim->nevents; i++)
        if (sim->events[i].t < best)
            best = sim->events[i].t;
    *out = best;
    return 1;
}

static void sim_send_cb(void *ctx, const rudp_seg_t *seg)
{
    rudp_sim_t *sim = (rudp_sim_t *)ctx;
    uint8_t buf[RUDP_HEADER_LEN + RUDP_MAX_PAYLOAD];
    size_t len;
    int copies = 1, k;

    sim->stats.sent++;

    /* 1) 丢包 */
    if (sim->cfg.loss > 0.0 && rng_unit(sim) < sim->cfg.loss) {
        sim->stats.lost++;
        return;
    }

    len = rudp_encode(seg, buf, sizeof(buf));
    if (len == 0)
        return;

    /* 2) 重复 */
    if (sim->cfg.duplicate > 0.0 && rng_unit(sim) < sim->cfg.duplicate) {
        copies = 2;
        sim->stats.duplicated++;
    }

    for (k = 0; k < copies; k++) {
        uint8_t out[RUDP_HEADER_LEN + RUDP_MAX_PAYLOAD];
        double t;

        memcpy(out, buf, len);

        /* 3) 比特翻转，让校验和真正起作用 */
        if (sim->cfg.bitflip > 0.0 && rng_unit(sim) < sim->cfg.bitflip) {
            uint32_t pos = (uint32_t)(rng_unit(sim) * (double)len);
            if (pos >= len)
                pos = (uint32_t)len - 1;
            out[pos] ^= 0xFF;
        }

        /* 4) 时延 + 抖动，一定概率乱序（提前到达） */
        t = sim->now + sim->cfg.delay;
        if (sim->cfg.jitter > 0.0)
            t += rng_unit(sim) * sim->cfg.jitter;
        if (sim->cfg.reorder > 0.0 && rng_unit(sim) < sim->cfg.reorder) {
            double back = rng_unit(sim) * sim->cfg.delay;
            t = (t - back > sim->now) ? t - back : sim->now;
            sim->stats.reordered++;
        }
        sim_push(sim, t, seg->dport, out, (uint16_t)len);
    }
}

static void sim_deliver(rudp_sim_t *sim, const rudp_event_t *e)
{
    rudp_conn_t *c = NULL;
    rudp_seg_t seg;
    int i;

    for (i = 0; i < sim->nendpoints; i++)
        if (sim->endpoints[i]->local_port == e->port)
            c = sim->endpoints[i];
    if (!c)
        return;

    if (rudp_decode(e->data, e->len, &seg) != 0) {
        sim->stats.checksum_errors++; /* 校验和错 → 直接丢 */
        c->stats.bad_segments++;
        return;
    }
    sim->stats.delivered++;
    rudp_on_segment(c, &seg);
}

static int sim_next_deadline(rudp_sim_t *sim, double *out)
{
    int i, found = 0;
    double best = 0.0, d;

    for (i = 0; i < sim->nendpoints; i++) {
        rudp_conn_t *c = sim->endpoints[i];
        if (!c->timer_active || c->state == RUDP_CLOSED || c->state == RUDP_LISTEN)
            continue;
        if (c->state == RUDP_TIME_WAIT)
            d = c->time_wait_at + 2.0 * c->msl;
        else
            d = c->timer_anchor + c->rto;
        if (!found || d < best) {
            best = d;
            found = 1;
        }
    }
    if (found)
        *out = best;
    return found;
}

void rudp_sim_init(rudp_sim_t *sim, const rudp_link_cfg_t *cfg)
{
    memset(sim, 0, sizeof(*sim));
    if (cfg)
        sim->cfg = *cfg;
    sim->rng = cfg && cfg->seed ? cfg->seed : 0x12345678u;
    if (sim->cfg.delay <= 0.0)
        sim->cfg.delay = 0.01;
    sim->now = 0.0;
}

void rudp_sim_attach(rudp_sim_t *sim, rudp_conn_t *c)
{
    if (sim->nendpoints >= RUDP_MAX_ENDPOINTS)
        return;
    sim->endpoints[sim->nendpoints++] = c;
    c->now = sim_now_cb;
    c->send_seg = sim_send_cb;
    c->ctx = sim;
}

int rudp_sim_run(rudp_sim_t *sim, int (*until)(void *), void *ud, double max_time)
{
    int guard = 0, stalled = 0;

    for (;;) {
        double before, ev_t = 0.0, dl = 0.0;
        int has_ev, has_dl, i;

        if (until && until(ud))
            return 1;
        if (sim->now > max_time)
            return 0;

        before = sim->now;
        has_ev = sim_earliest(sim, &ev_t);
        has_dl = sim_next_deadline(sim, &dl);

        if (!has_ev && !has_dl)
            return until ? (until(ud) ? 1 : 0) : 1;

        if (has_ev && (!has_dl || ev_t <= dl)) {
            rudp_event_t e;
            sim_pop(sim, &e);
            if (e.t > sim->now)
                sim->now = e.t;
            sim_deliver(sim, &e);
        } else if (dl > sim->now) {
            sim->now = dl;
        }

        for (i = 0; i < sim->nendpoints; i++)
            rudp_on_timer(sim->endpoints[i]);

        if (sim->now == before)
            stalled++;
        else
            stalled = 0;
        if (stalled > 5000) /* 时钟不前进 → 计时器逻辑死循环 */
            return 0;
        if (++guard > 500000)
            return 0;
    }
}

/* ---------------- 实验台：握手 + 传输 + 挥手 ---------------- */
struct lab_impl {
    rudp_lab_t pub;       /* 必须放在首位，便于安全地向上转型 */
    rudp_sim_t sim;
    rudp_conn_t client;
    rudp_conn_t server;
    uint32_t expect_len;
};

static int lab_cond_established(void *ud)
{
    struct lab_impl *impl = (struct lab_impl *)ud;
    return impl->client.state == RUDP_ESTABLISHED && impl->server.state == RUDP_ESTABLISHED;
}

static int lab_cond_received(void *ud)
{
    struct lab_impl *impl = (struct lab_impl *)ud;
    return impl->server.rx_len >= impl->expect_len;
}

static int lab_cond_server_close_wait(void *ud)
{
    struct lab_impl *impl = (struct lab_impl *)ud;
    return impl->server.state == RUDP_CLOSE_WAIT;
}

static int lab_cond_both_closed(void *ud)
{
    struct lab_impl *impl = (struct lab_impl *)ud;
    return impl->client.state == RUDP_CLOSED && impl->server.state == RUDP_CLOSED;
}

rudp_lab_t *rudp_lab_new(const rudp_link_cfg_t *cfg, uint32_t mss, uint32_t rx_cap,
                         uint32_t init_cwnd_segs, uint32_t ssthresh_segs)
{
    struct lab_impl *impl = (struct lab_impl *)calloc(1, sizeof(*impl));

    if (!impl)
        return NULL;
    rudp_sim_init(&impl->sim, cfg);
    rudp_conn_init(&impl->client, 10001, 9000, 1000, 0);
    rudp_conn_init(&impl->server, 9000, 10001, 5000, 1);
    rudp_conn_set_buffers(&impl->client, rx_cap, mss, init_cwnd_segs, ssthresh_segs);
    rudp_conn_set_buffers(&impl->server, rx_cap, mss, init_cwnd_segs, ssthresh_segs);
    rudp_sim_attach(&impl->sim, &impl->client);
    rudp_sim_attach(&impl->sim, &impl->server);

    impl->pub.sim = &impl->sim;
    impl->pub.client = &impl->client;
    impl->pub.server = &impl->server;
    return &impl->pub;
}

void rudp_lab_free(rudp_lab_t *lab)
{
    free((struct lab_impl *)lab);
}

int rudp_lab_handshake(rudp_lab_t *lab)
{
    struct lab_impl *impl = (struct lab_impl *)lab;

    rudp_connect(&impl->client);
    return rudp_sim_run(&impl->sim, lab_cond_established, impl, 5.0);
}

int rudp_lab_transfer(rudp_lab_t *lab, const uint8_t *payload, uint32_t len, int close_after)
{
    struct lab_impl *impl = (struct lab_impl *)lab;
    int ok;

    if (!rudp_lab_handshake(lab))
        return 0;
    if (len > RUDP_TX_CAP)
        return 0;
    if (rudp_send(&impl->client, payload, len) != 0)
        return 0;

    impl->expect_len = len;
    ok = rudp_sim_run(&impl->sim, lab_cond_received, impl, 120.0);

    if (close_after) {
        rudp_close(&impl->client);
        rudp_sim_run(&impl->sim, lab_cond_server_close_wait, impl, impl->sim.now + 30.0);
        rudp_close(&impl->server);
        rudp_sim_run(&impl->sim, lab_cond_both_closed, impl, impl->sim.now + 30.0);
    }
    return ok;
}