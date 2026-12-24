/* Reno 拥塞控制：慢启动 / 拥塞避免 / 快重传快恢复，按 408 教材语义实现。
 *
 * 单位：cwnd / ssthresh 用字节，但取整到整数个 MSS，保证 408 计算题里
 * 得到的窗口序列都是整数（1、2、4、8、9……）。
 */
#include "reliable_transport.h"

#include <string.h>

static void cc_record(rudp_cc_t *cc, uint8_t event, double now)
{
    rudp_cc_sample_t *s;
    if (cc->nsamples >= RUDP_MAX_SAMPLES)
        return;
    s = &cc->samples[cc->nsamples++];
    s->t = now;
    s->cwnd = cc->cwnd;
    s->ssthresh = cc->ssthresh;
    s->phase = (uint8_t)cc->phase;
    s->event = event;
}

void rudp_cc_init(rudp_cc_t *cc, uint32_t mss, uint32_t init_cwnd_segs, uint32_t ssthresh_segs)
{
    memset(cc, 0, sizeof(*cc));
    cc->mss = mss ? mss : 500;
    if (ssthresh_segs < 2)
        ssthresh_segs = 2;
    if (init_cwnd_segs < 1)
        init_cwnd_segs = 1;
    cc->ssthresh = (double)ssthresh_segs * (double)cc->mss;
    cc->cwnd = (double)init_cwnd_segs * (double)cc->mss;
    cc->phase = RUDP_CC_SLOW_START;
    cc_record(cc, RUDP_CC_EV_PHASE, 0.0);
}

/* ssthresh = cwnd/2，四舍五入到整数个 MSS，且不低于 2 个 MSS */
static double cc_halve(double cwnd, uint32_t mss)
{
    double segs = cwnd / (double)mss;
    double half = (double)(long)(segs / 2.0 + 0.5);
    if (half < 2.0)
        half = 2.0;
    return half * (double)mss;
}

void rudp_cc_on_new_ack(rudp_cc_t *cc, uint32_t acked_bytes, double now)
{
    if (acked_bytes == 0)
        return;

    if (cc->phase == RUDP_CC_FAST_RECOVERY) {
        /* 快恢复退出：窗口收缩回 ssthresh，转入拥塞避免 */
        cc->cwnd = cc->ssthresh;
        cc->phase = RUDP_CC_CONG_AVOID;
        cc->dup_acks = 0;
        cc_record(cc, RUDP_CC_EV_PHASE, now);
        return;
    }
    if (cc->phase == RUDP_CC_SLOW_START) {
        /* 每确认一个 MSS 就 +1 MSS，等价于每经过一个 RTT 翻倍 */
        cc->cwnd += (double)acked_bytes;
        if (cc->cwnd >= cc->ssthresh) {
            cc->cwnd = cc->ssthresh;
            cc->phase = RUDP_CC_CONG_AVOID;
            cc_record(cc, RUDP_CC_EV_PHASE, now);
        } else {
            cc_record(cc, RUDP_CC_EV_ACK, now);
        }
        return;
    }
    /* 拥塞避免：每个 ACK 增加 MSS*MSS/cwnd，一个 RTT 累计正好 +1 MSS */
    cc->cwnd += ((double)cc->mss * (double)acked_bytes) / cc->cwnd;
    cc_record(cc, RUDP_CC_EV_ACK, now);
}

int rudp_cc_on_dup_ack(rudp_cc_t *cc, double now)
{
    cc->dup_acks++;
    if (cc->dup_acks == 3 && cc->phase != RUDP_CC_FAST_RECOVERY) {
        cc->ssthresh = cc_halve(cc->cwnd, cc->mss);
        cc->cwnd = cc->ssthresh + 3.0 * (double)cc->mss;
        cc->phase = RUDP_CC_FAST_RECOVERY;
        cc->fast_retransmits++;
        cc_record(cc, RUDP_CC_EV_DUP, now);
        return 1;
    }
    if (cc->phase == RUDP_CC_FAST_RECOVERY && cc->dup_acks > 3) {
        cc->cwnd += (double)cc->mss; /* 快恢复期间每多一个重复 ACK，窗口膨胀 1 MSS */
        cc_record(cc, RUDP_CC_EV_DUP, now);
    }
    return 0;
}

void rudp_cc_on_timeout(rudp_cc_t *cc, double now)
{
    cc->timeouts++;
    cc->ssthresh = cc_halve(cc->cwnd, cc->mss);
    cc->cwnd = (double)cc->mss; /* 回到 1 个 MSS */
    cc->phase = RUDP_CC_SLOW_START;
    cc->dup_acks = 0;
    cc_record(cc, RUDP_CC_EV_TIMEOUT, now);
}

uint32_t rudp_cc_window(const rudp_cc_t *cc, uint32_t peer_window)
{
    double w = cc->cwnd < (double)peer_window ? cc->cwnd : (double)peer_window;
    if (w <= 0.0)
        return 0;
    return (uint32_t)w;
}

const char *rudp_cc_phase_name(int phase)
{
    switch (phase) {
    case RUDP_CC_SLOW_START:
        return "慢启动";
    case RUDP_CC_CONG_AVOID:
        return "拥塞避免";
    case RUDP_CC_FAST_RECOVERY:
        return "快恢复";
    default:
        return "未知";
    }
}