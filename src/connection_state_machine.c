/* 可靠传输连接：三次握手、四次挥手、滑动窗口、超时重传、流量控制。
 *
 * 与 408 教材一一对应：
 * - 序号按字节编号，确认号 = 期望收到的下一个字节序号（累计确认）
 * - 发送窗口 = min(cwnd, rwnd)
 * - RTO = SRTT + 4*RTTVAR（Jacobson），超时后指数退避
 * - Karn 算法：被重传过的段不参与 RTT 采样
 * - 3 个重复 ACK → 快重传；超时 → ssthresh 减半、cwnd 归 1
 */
#include "reliable_transport.h"

#include <string.h>

#define SENT_KIND_SYN 0
#define SENT_KIND_DATA 1
#define SENT_KIND_FIN 2

static double conn_now(rudp_conn_t *c)
{
    return c->now ? c->now(c->ctx) : 0.0;
}

static void conn_set_state(rudp_conn_t *c, rudp_state_t s)
{
    if (c->state == s)
        return;
    c->state = s;
    if (c->nstates < RUDP_MAX_STATES) {
        c->states[c->nstates].t = conn_now(c);
        c->states[c->nstates].state = (uint8_t)s;
        c->nstates++;
    }
    if (s == RUDP_TIME_WAIT) {
        /* 进入 TIME_WAIT 启动 2MSL 计时 */
        c->time_wait_at = conn_now(c);
        c->timer_active = 1;
        c->timer_anchor = c->time_wait_at;
    }
}

static uint32_t conn_rwnd(rudp_conn_t *c)
{
    uint32_t used = c->rx_len;
    int i;
    uint32_t w;

    for (i = 0; i < c->nooo; i++)
        used += c->ooo[i].len;
    if (used >= c->rx_cap)
        return 0;
    w = c->rx_cap - used;
    if (w > 65535u) /* 窗口字段只有 16 位 */
        w = 65535u;
    return w;
}

static int sent_add(rudp_conn_t *c, uint32_t seq, uint32_t len, uint8_t kind, double now)
{
    rudp_sent_t *s;
    if (c->nsent >= RUDP_MAX_SENT)
        return -1;
    s = &c->sent[c->nsent++];
    s->seq = seq;
    s->len = len;
    s->sent_at = now;
    s->kind = kind;
    s->retransmitted = 0;
    return 0;
}

static rudp_sent_t *sent_find(rudp_conn_t *c, uint32_t seq)
{
    int i;
    for (i = 0; i < c->nsent; i++)
        if (c->sent[i].seq == seq)
            return &c->sent[i];
    return NULL;
}

static void conn_emit(rudp_conn_t *c, uint32_t seq, uint8_t flags,
                      const uint8_t *payload, uint32_t len)
{
    rudp_seg_t seg;

    memset(&seg, 0, sizeof(seg));
    seg.sport = c->local_port;
    seg.dport = c->remote_port;
    seg.seq = seq;
    seg.ack = c->rcv_nxt;
    seg.flags = flags;
    seg.data_off = RUDP_HEADER_LEN / 4;
    seg.window = (uint16_t)conn_rwnd(c);
    seg.len = (uint16_t)len;
    if (len > 0 && payload)
        memcpy(seg.payload, payload, len);

    c->stats.sent_segments++;
    if (c->send_seg)
        c->send_seg(c->ctx, &seg);
}

static void conn_arm(rudp_conn_t *c)
{
    c->timer_active = 1;
    c->timer_anchor = conn_now(c);
}

static void conn_rtt_sample(rudp_conn_t *c, double sample)
{
    double rto, d;

    if (sample <= 0.0)
        return;
    c->stats.rtt_samples++;
    if (c->srtt <= 0.0) {
        c->srtt = sample;
        c->rttvar = sample / 2.0;
    } else {
        d = c->srtt - sample;
        if (d < 0.0)
            d = -d;
        c->rttvar = 0.75 * c->rttvar + 0.25 * d;
        c->srtt = 0.875 * c->srtt + 0.125 * sample;
    }
    rto = c->srtt + 4.0 * c->rttvar;
    if (rto < c->rto_min)
        rto = c->rto_min;
    if (rto > c->rto_max)
        rto = c->rto_max;
    c->rto = rto;
}

/* 确认号推进：删掉已确认段、更新拥塞窗口、推进挥手状态 */
static void conn_ack_advanced(rudp_conn_t *c, uint32_t new_ack)
{
    double now = conn_now(c);
    uint32_t data_acked = 0;
    rudp_sent_t *oldest;
    int i, w;

    if (new_ack <= c->snd_una)
        return;

    oldest = sent_find(c, c->snd_una);
    /* Karn 算法：只有从未重传过的纯数据段才可用于 RTT 采样 */
    if (oldest && oldest->kind == SENT_KIND_DATA && !oldest->retransmitted)
        conn_rtt_sample(c, now - oldest->sent_at);

    w = 0;
    for (i = 0; i < c->nsent; i++) {
        if (c->sent[i].seq < new_ack) {
            if (c->sent[i].kind == SENT_KIND_DATA)
                data_acked += c->sent[i].len;
        } else {
            c->sent[w++] = c->sent[i];
        }
    }
    c->nsent = w;
    c->snd_una = new_ack;

    if (data_acked > 0) /* SYN/FIN 占序号但不算数据，不推动 cwnd */
        rudp_cc_on_new_ack(&c->cc, data_acked, now);

    /* 收到新确认 → RTO 退避复位 */
    if (c->srtt > 0.0) {
        double base = c->srtt + 4.0 * c->rttvar;
        if (base < c->rto_min)
            base = c->rto_min;
        if (base > c->rto_max)
            base = c->rto_max;
        c->rto = base;
    }

    /* FIN 被确认，推进四次挥手 */
    if (c->fin_seq && new_ack > c->fin_seq) {
        if (c->state == RUDP_FIN_WAIT_1)
            conn_set_state(c, RUDP_FIN_WAIT_2);
        else if (c->state == RUDP_CLOSING)
            conn_set_state(c, RUDP_TIME_WAIT);
        else if (c->state == RUDP_LAST_ACK)
            conn_set_state(c, RUDP_CLOSED);
    }
}

static void conn_retransmit(rudp_conn_t *c, uint32_t seq, double now)
{
    rudp_sent_t *s = sent_find(c, seq);
    uint32_t off, n;

    if (!s)
        return;
    if (s->kind == SENT_KIND_SYN) {
        conn_emit(c, seq, RUDP_SYN, NULL, 0);
    } else if (s->kind == SENT_KIND_FIN) {
        conn_emit(c, seq, RUDP_FIN | RUDP_ACK, NULL, 0);
    } else {
        off = seq - c->tx_base;
        n = s->len;
        if (off >= c->tx_len)
            n = 0;
        else if (off + n > c->tx_len)
            n = c->tx_len - off;
        conn_emit(c, seq, RUDP_ACK | RUDP_PSH, n ? c->tx + off : NULL, n);
    }
    s->retransmitted = 1; /* 此后不再用这个段采样 RTT */
    s->sent_at = now;
    c->stats.retransmissions++;
}

static void conn_try_send(rudp_conn_t *c)
{
    double now = conn_now(c);
    uint32_t window, limit, offset, n, avail;

    if (c->state != RUDP_ESTABLISHED && c->state != RUDP_CLOSE_WAIT)
        return;
    window = rudp_cc_window(&c->cc, c->peer_window);
    limit = c->snd_una + window;
    while (c->snd_nxt < limit) {
        if (c->snd_nxt < c->tx_base)
            break;
        offset = c->snd_nxt - c->tx_base;
        if (offset >= c->tx_len)
            break;
        avail = c->tx_len - offset;
        n = c->mss;
        if (n > avail)
            n = avail;
        if (limit - c->snd_nxt < n)
            n = limit - c->snd_nxt;
        if (n == 0)
            break;
        conn_emit(c, c->snd_nxt, RUDP_ACK | RUDP_PSH, c->tx + offset, n);
        if (sent_add(c, c->snd_nxt, n, SENT_KIND_DATA, now) < 0)
            break;
        c->snd_nxt += n;
        if (!c->timer_active)
            conn_arm(c);
    }
}

static void conn_send_fin(rudp_conn_t *c)
{
    double now = conn_now(c);
    uint32_t seq = c->snd_nxt;

    sent_add(c, seq, 1, SENT_KIND_FIN, now);
    c->snd_nxt++;
    c->fin_seq = seq;
    conn_emit(c, seq, RUDP_FIN | RUDP_ACK, NULL, 0);
    conn_arm(c);
}

static void conn_process_ack(rudp_conn_t *c, const rudp_seg_t *seg, double now)
{
    if (seg->ack > c->snd_una) {
        if (seg->ack > c->snd_nxt)
            return; /* 确认了还没发出的数据 → 非法 ACK，丢弃 */
        c->peer_window = seg->window;
        conn_ack_advanced(c, seg->ack);
        if (c->nsent > 0)
            conn_arm(c);
        else
            c->timer_active = 0;
        conn_try_send(c);
    } else if (seg->ack == c->snd_una && c->nsent > 0) {
        c->stats.dup_acks++;
        c->dup_acks++;
        if (rudp_cc_on_dup_ack(&c->cc, now)) {
            c->stats.fast_retransmits++;
            conn_retransmit(c, c->snd_una, now);
        }
        conn_try_send(c); /* 快恢复期间窗口膨胀，可能可以多发 */
    } else if (seg->window != c->peer_window) {
        c->peer_window = seg->window;
        conn_try_send(c);
    }
}

static void conn_process_data(rudp_conn_t *c, const rudp_seg_t *seg)
{
    uint32_t len = seg->len;
    uint32_t end = seg->seq + len;
    int i, idx, exists;

    if (seg->seq == c->rcv_nxt) {
        if (c->rx_len + len > RUDP_RX_CAP)
            return; /* 缓存满，丢弃等重传 */
        memcpy(c->rx + c->rx_len, seg->payload, len);
        c->rx_len += len;
        c->rcv_nxt = end;
        /* 把乱序缓存里已经连续的部分拼上来 */
        for (;;) {
            idx = -1;
            for (i = 0; i < c->nooo; i++)
                if (c->ooo[i].seq == c->rcv_nxt) {
                    idx = i;
                    break;
                }
            if (idx < 0)
                break;
            if (c->rx_len + c->ooo[idx].len > RUDP_RX_CAP)
                break;
            memcpy(c->rx + c->rx_len, c->ooo[idx].data, c->ooo[idx].len);
            c->rx_len += c->ooo[idx].len;
            c->rcv_nxt += c->ooo[idx].len;
            c->ooo[idx] = c->ooo[c->nooo - 1];
            c->nooo--;
        }
        conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0);
        return;
    }

    if (seg->seq > c->rcv_nxt && end <= c->rcv_nxt + conn_rwnd(c)) {
        exists = 0;
        for (i = 0; i < c->nooo; i++)
            if (c->ooo[i].seq == seg->seq)
                exists = 1;
        if (!exists && c->nooo < RUDP_MAX_OOO && len <= RUDP_MAX_PAYLOAD) {
            rudp_ooo_t *o = &c->ooo[c->nooo++];
            o->seq = seg->seq;
            o->len = len;
            memcpy(o->data, seg->payload, len);
            c->stats.ooo_buffered++;
        }
    }
    /* 乱序/重复/越界都回重复 ACK，催促发送端重传 */
    conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0);
}

static void conn_process_fin(rudp_conn_t *c, const rudp_seg_t *seg, double now)
{
    uint32_t fin_seq = seg->seq + seg->len;

    (void)now;
    if (fin_seq == c->rcv_nxt) {
        c->rcv_nxt++;
        c->peer_fin = 1;
        conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0);
        if (c->state == RUDP_ESTABLISHED) {
            conn_set_state(c, RUDP_CLOSE_WAIT);
        } else if (c->state == RUDP_FIN_WAIT_1) {
            if (c->fin_seq && c->snd_una > c->fin_seq)
                conn_set_state(c, RUDP_TIME_WAIT);
            else
                conn_set_state(c, RUDP_CLOSING);
        } else if (c->state == RUDP_FIN_WAIT_2) {
            conn_set_state(c, RUDP_TIME_WAIT);
        }
    } else if (c->peer_fin) {
        conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0); /* 重复 FIN，重发 ACK */
    }
}

void rudp_conn_init(rudp_conn_t *c, uint16_t lport, uint16_t rport, uint32_t iss, int passive)
{
    memset(c, 0, sizeof(*c));
    c->local_port = lport;
    c->remote_port = rport;
    c->iss = iss;
    c->snd_una = iss;
    c->snd_nxt = iss;
    c->tx_base = iss + 1;
    c->rx_cap = RUDP_RX_CAP;
    c->peer_window = RUDP_RX_CAP;
    c->mss = 500;
    c->rto = 0.2;
    c->rto_min = 0.05;
    c->rto_max = 2.0;
    c->msl = 0.1;
    c->state = passive ? RUDP_LISTEN : RUDP_CLOSED;
    c->name = passive ? "server" : "client";
    c->nstates = 1;
    c->states[0].t = 0.0;
    c->states[0].state = (uint8_t)c->state;
    rudp_cc_init(&c->cc, c->mss, 1, 64);
}

void rudp_conn_set_buffers(rudp_conn_t *c, uint32_t rx_cap, uint32_t mss,
                           uint32_t init_cwnd_segs, uint32_t ssthresh_segs)
{
    if (rx_cap > RUDP_RX_CAP)
        rx_cap = RUDP_RX_CAP;
    if (rx_cap > 65535u)
        rx_cap = 65535u;
    if (rx_cap < 1)
        rx_cap = 1;
    c->rx_cap = rx_cap;
    c->peer_window = rx_cap;

    if (mss < 1)
        mss = 1;
    if (mss > RUDP_MAX_PAYLOAD)
        mss = RUDP_MAX_PAYLOAD;
    c->mss = mss;
    rudp_cc_init(&c->cc, mss, init_cwnd_segs, ssthresh_segs);
}

void rudp_connect(rudp_conn_t *c)
{
    double now = conn_now(c);

    if (c->state != RUDP_CLOSED)
        return;
    sent_add(c, c->iss, 1, SENT_KIND_SYN, now);
    c->snd_nxt = c->iss + 1;
    conn_emit(c, c->iss, RUDP_SYN, NULL, 0);
    conn_set_state(c, RUDP_SYN_SENT);
    conn_arm(c);
}

int rudp_send(rudp_conn_t *c, const void *data, uint32_t len)
{
    if (c->state != RUDP_ESTABLISHED && c->state != RUDP_CLOSE_WAIT)
        return -1;
    if (len > RUDP_TX_CAP - c->tx_len)
        return -1;
    if (len > 0) {
        memcpy(c->tx + c->tx_len, data, len);
        c->tx_len += len;
    }
    conn_try_send(c);
    return 0;
}

uint32_t rudp_read(rudp_conn_t *c, void *buf, uint32_t cap)
{
    uint32_t n = c->rx_len;

    if (n > cap)
        n = cap;
    if (n == 0)
        return 0;
    memcpy(buf, c->rx, n);
    memmove(c->rx, c->rx + n, c->rx_len - n);
    c->rx_len -= n;
    /* 应用层取走数据 → 窗口变大，立刻通告对端 */
    conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0);
    return n;
}

void rudp_close(rudp_conn_t *c)
{
    if (c->state == RUDP_ESTABLISHED) {
        conn_send_fin(c);
        conn_set_state(c, RUDP_FIN_WAIT_1);
    } else if (c->state == RUDP_CLOSE_WAIT) {
        conn_send_fin(c);
        conn_set_state(c, RUDP_LAST_ACK);
    }
}

void rudp_on_segment(rudp_conn_t *c, const rudp_seg_t *seg)
{
    double now = conn_now(c);

    c->stats.recv_segments++;
    if (c->state == RUDP_CLOSED)
        return;
    if (seg->flags & RUDP_RST) {
        conn_set_state(c, RUDP_CLOSED);
        return;
    }

    if (c->state == RUDP_LISTEN) {
        if (seg->flags & RUDP_SYN) {
            c->remote_port = seg->sport;
            c->rcv_nxt = seg->seq + 1;
            c->peer_window = seg->window;
            c->snd_nxt = c->iss + 1;
            sent_add(c, c->iss, 1, SENT_KIND_SYN, now);
            conn_emit(c, c->iss, RUDP_SYN | RUDP_ACK, NULL, 0);
            conn_set_state(c, RUDP_SYN_RCVD);
        }
        return;
    }

    if (c->state == RUDP_SYN_SENT) {
        if ((seg->flags & RUDP_SYN) && (seg->flags & RUDP_ACK) && seg->ack == c->iss + 1) {
            c->rcv_nxt = seg->seq + 1;
            c->peer_window = seg->window;
            conn_ack_advanced(c, seg->ack);
            conn_set_state(c, RUDP_ESTABLISHED);
            conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0); /* 第三次握手 */
        }
        return;
    }

    if (c->state == RUDP_SYN_RCVD) {
        if (seg->flags & RUDP_SYN) { /* 对端没收到 SYN+ACK，重发 */
            conn_emit(c, c->iss, RUDP_SYN | RUDP_ACK, NULL, 0);
            return;
        }
        if ((seg->flags & RUDP_ACK) && seg->ack == c->iss + 1) {
            conn_ack_advanced(c, seg->ack);
            conn_set_state(c, RUDP_ESTABLISHED);
        }
        return;
    }

    if (c->state == RUDP_TIME_WAIT) {
        if (seg->flags & RUDP_FIN) /* 最后一个 ACK 丢了，对端重发 FIN */
            conn_emit(c, c->snd_nxt, RUDP_ACK, NULL, 0);
        return;
    }

    if (seg->flags & RUDP_ACK)
        conn_process_ack(c, seg, now);
    if (seg->len > 0)
        conn_process_data(c, seg);
    if (seg->flags & RUDP_FIN)
        conn_process_fin(c, seg, now);
}

void rudp_on_bytes(rudp_conn_t *c, const uint8_t *buf, uint32_t len)
{
    rudp_seg_t seg;

    if (rudp_decode(buf, len, &seg) == 0)
        rudp_on_segment(c, &seg);
    else
        c->stats.bad_segments++; /* 校验和错或首部非法 → 丢弃 */
}

void rudp_on_timer(rudp_conn_t *c)
{
    double now = conn_now(c);

    if (c->state == RUDP_TIME_WAIT) {
        if (now - c->time_wait_at >= 2.0 * c->msl - 1e-9) {
            conn_set_state(c, RUDP_CLOSED);
            c->timer_active = 0;
        }
        return;
    }
    if (!c->timer_active || c->state == RUDP_LISTEN || c->state == RUDP_CLOSED) {
        c->timer_active = 0;
        return;
    }
    if (now - c->timer_anchor < c->rto - 1e-9)
        return;

    c->stats.timeouts++;
    if (c->nsent == 0) {
        c->timer_active = 0;
        return;
    }
    /* 重传上限：连续超时 8 次仍未确认 FIN，强制关闭（对应 TCP 的重传次数上限，
     * 否则丢包严重时被动关闭方会永远停在 LAST_ACK） */
    if ((c->state == RUDP_LAST_ACK || c->state == RUDP_CLOSING) && c->stats.timeouts > 8) {
        conn_set_state(c, RUDP_CLOSED);
        c->timer_active = 0;
        return;
    }
    if (c->state == RUDP_ESTABLISHED || c->state == RUDP_FIN_WAIT_1 ||
        c->state == RUDP_FIN_WAIT_2 || c->state == RUDP_CLOSE_WAIT ||
        c->state == RUDP_LAST_ACK) {
        rudp_cc_on_timeout(&c->cc, now);
        c->dup_acks = 0;
    }
    conn_retransmit(c, c->snd_una, now);
    c->rto *= 2.0; /* 指数退避 */
    if (c->rto > c->rto_max)
        c->rto = c->rto_max;
    c->timer_anchor = now;
}

const char *rudp_state_name(rudp_state_t s)
{
    switch (s) {
    case RUDP_CLOSED: return "CLOSED";
    case RUDP_LISTEN: return "LISTEN";
    case RUDP_SYN_SENT: return "SYN_SENT";
    case RUDP_SYN_RCVD: return "SYN_RCVD";
    case RUDP_ESTABLISHED: return "ESTABLISHED";
    case RUDP_FIN_WAIT_1: return "FIN_WAIT_1";
    case RUDP_FIN_WAIT_2: return "FIN_WAIT_2";
    case RUDP_CLOSING: return "CLOSING";
    case RUDP_CLOSE_WAIT: return "CLOSE_WAIT";
    case RUDP_LAST_ACK: return "LAST_ACK";
    case RUDP_TIME_WAIT: return "TIME_WAIT";
    default: return "UNKNOWN";
    }
}