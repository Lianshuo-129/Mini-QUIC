/* 实验台：跑三种链路质量，输出 408 风格对比表、状态机轨迹、cwnd 曲线（CSV + SVG）。
 *
 * 用法：make demo 或 ./tools/experiment_report
 */
#include "reliable_transport.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#include <direct.h>
#define MAKE_DIR(p) _mkdir(p)
#else
#include <sys/stat.h>
#define MAKE_DIR(p) mkdir(p, 0755)
#endif

static void fill(uint8_t *p, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n; i++)
        p[i] = (uint8_t)((i * 31u + 7u) & 0xFFu);
}

static void print_states(const char *who, const rudp_conn_t *c)
{
    int i;
    printf("  %-6s: ", who);
    for (i = 0; i < c->nstates; i++) {
        printf("%s", rudp_state_name((rudp_state_t)c->states[i].state));
        if (i + 1 < c->nstates)
            printf(" -> ");
    }
    printf("\n");
}

static double max_cwnd_mss(const rudp_conn_t *c)
{
    double m = 0.0;
    int i;
    for (i = 0; i < c->cc.nsamples; i++)
        if (c->cc.samples[i].cwnd > m)
            m = c->cc.samples[i].cwnd;
    return m / (double)c->mss;
}

static int run_case(const char *name, double loss, double reorder, double duplicate,
                    double bitflip, uint32_t bytes, rudp_lab_t **keep)
{
    rudp_link_cfg_t cfg;
    rudp_lab_t *lab;
    uint8_t *payload;
    int ok, same;

    memset(&cfg, 0, sizeof(cfg));
    cfg.delay = 0.01;
    cfg.loss = loss;
    cfg.reorder = reorder;
    cfg.duplicate = duplicate;
    cfg.bitflip = bitflip;
    cfg.seed = 7;

    payload = (uint8_t *)malloc(bytes);
    if (!payload)
        return 0;
    fill(payload, bytes);

    lab = rudp_lab_new(&cfg, 500, 60000, 1, 64);
    if (!lab) {
        free(payload);
        return 0;
    }
    ok = rudp_lab_transfer(lab, payload, bytes, 1);
    same = ok && lab->server->rx_len == bytes &&
           memcmp(lab->server->rx, payload, bytes) == 0;

    printf("%-12s %7u %6s %8u %6u %10.4f %8.4f %12.1f %9.3f\n",
           name, bytes, same ? "完整" : "错误",
           lab->client->stats.retransmissions, lab->client->stats.timeouts,
           lab->client->srtt, lab->client->rto,
           max_cwnd_mss(lab->client), lab->sim->now);

    if (keep)
        *keep = lab;
    else
        rudp_lab_free(lab);
    free(payload);
    return same;
}

static void write_csv(const char *path, const rudp_conn_t *c)
{
    FILE *f = fopen(path, "w");
    int i;

    if (!f) {
        printf("  (无法写入 %s)\n", path);
        return;
    }
    fprintf(f, "index,time_s,cwnd_mss,ssthresh_mss,phase,event\n");
    for (i = 0; i < c->cc.nsamples; i++) {
        const rudp_cc_sample_t *s = &c->cc.samples[i];
        static const char *ev[] = { "ACK", "DUP_ACK", "TIMEOUT", "PHASE" };
        fprintf(f, "%d,%.6f,%.3f,%.3f,%s,%s\n", i, s->t,
                s->cwnd / (double)c->mss, s->ssthresh / (double)c->mss,
                rudp_cc_phase_name(s->phase), ev[s->event & 3]);
    }
    fclose(f);
    printf("  cwnd 数据已写入 %s\n", path);
}

static void write_svg(const char *path, const rudp_conn_t *c, const char *title)
{
    const int W = 920, H = 360, ML = 70, MR = 30, MT = 40, MB = 60;
    const int PW = W - ML - MR, PH = H - MT - MB;
    FILE *f = fopen(path, "w");
    int i, n = c->cc.nsamples;
    double tmax = 0.0, ymax = 1.0, x, y;

    if (!f) {
        printf("  (无法写入 %s)\n", path);
        return;
    }
    for (i = 0; i < n; i++) {
        if (c->cc.samples[i].t > tmax)
            tmax = c->cc.samples[i].t;
        if (c->cc.samples[i].cwnd / (double)c->mss > ymax)
            ymax = c->cc.samples[i].cwnd / (double)c->mss;
    }
    if (tmax <= 0.0)
        tmax = 1.0;
    ymax = ymax * 1.15 + 0.5;

    fprintf(f, "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%d\" height=\"%d\" "
               "viewBox=\"0 0 %d %d\" font-family=\"Segoe UI,Helvetica,Arial,sans-serif\">\n",
            W, H, W, H);
    fprintf(f, "<rect width=\"100%%\" height=\"100%%\" fill=\"#ffffff\"/>\n");
    fprintf(f, "<text x=\"%d\" y=\"26\" font-size=\"16\" font-weight=\"600\" fill=\"#1f2937\">%s</text>\n",
            ML, title);

    /* 坐标轴与网格 */
    fprintf(f, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" stroke=\"#9ca3af\"/>\n",
            ML, MT + PH, ML + PW, MT + PH);
    fprintf(f, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" stroke=\"#9ca3af\"/>\n",
            ML, MT, ML, MT + PH);
    for (i = 0; i <= 4; i++) {
        double gx = ML + PW * (double)i / 4.0;
        fprintf(f, "<line x1=\"%.1f\" y1=\"%d\" x2=\"%.1f\" y2=\"%d\" stroke=\"#f1f5f9\"/>\n",
                gx, MT, gx, MT + PH);
        fprintf(f, "<text x=\"%.1f\" y=\"%d\" font-size=\"11\" fill=\"#6b7280\" text-anchor=\"middle\">%.2f</text>\n",
                gx, MT + PH + 18, tmax * (double)i / 4.0);
    }
    for (i = 0; i <= 4; i++) {
        double gy = MT + PH - PH * (double)i / 4.0;
        fprintf(f, "<line x1=\"%d\" y1=\"%.1f\" x2=\"%d\" y2=\"%.1f\" stroke=\"#f1f5f9\"/>\n",
                ML, gy, ML + PW, gy);
        fprintf(f, "<text x=\"%d\" y=\"%.1f\" font-size=\"11\" fill=\"#6b7280\" text-anchor=\"end\">%.1f</text>\n",
                ML - 8, gy + 4, ymax * (double)i / 4.0);
    }
    fprintf(f, "<text x=\"%d\" y=\"%d\" font-size=\"12\" fill=\"#374151\" text-anchor=\"middle\">时间 (s)</text>\n",
            ML + PW / 2, H - 14);
    fprintf(f, "<text x=\"%d\" y=\"%d\" font-size=\"12\" fill=\"#374151\" transform=\"rotate(-90 %d %d)\" "
               "text-anchor=\"middle\">cwnd (MSS)</text>\n",
            ML - 46, MT + PH / 2, ML - 46, MT + PH / 2);

    /* cwnd 曲线 */
    fprintf(f, "<polyline fill=\"none\" stroke=\"#2563eb\" stroke-width=\"2\" points=\"");
    for (i = 0; i < n; i++) {
        x = ML + PW * (c->cc.samples[i].t / tmax);
        y = MT + PH - PH * ((c->cc.samples[i].cwnd / (double)c->mss) / ymax);
        fprintf(f, "%.1f,%.1f ", x, y);
    }
    fprintf(f, "\"/>\n");

    /* 标记超时（红）与快重传（橙） */
    for (i = 0; i < n; i++) {
        const rudp_cc_sample_t *s = &c->cc.samples[i];
        if (s->event == RUDP_CC_EV_TIMEOUT || s->event == RUDP_CC_EV_DUP) {
            x = ML + PW * (s->t / tmax);
            y = MT + PH - PH * ((s->cwnd / (double)c->mss) / ymax);
            fprintf(f, "<circle cx=\"%.1f\" cy=\"%.1f\" r=\"3.5\" fill=\"%s\"/>\n",
                    x, y, s->event == RUDP_CC_EV_TIMEOUT ? "#dc2626" : "#f59e0b");
        }
    }

    /* 图例 */
    fprintf(f, "<circle cx=\"%d\" cy=\"%d\" r=\"4\" fill=\"#2563eb\"/>"
               "<text x=\"%d\" y=\"%d\" font-size=\"12\" fill=\"#374151\">cwnd</text>\n",
            ML + 10, H - 34, ML + 20, H - 30);
    fprintf(f, "<circle cx=\"%d\" cy=\"%d\" r=\"4\" fill=\"#dc2626\"/>"
               "<text x=\"%d\" y=\"%d\" font-size=\"12\" fill=\"#374151\">超时(cwnd→1)</text>\n",
            ML + 80, H - 34, ML + 90, H - 30);
    fprintf(f, "<circle cx=\"%d\" cy=\"%d\" r=\"4\" fill=\"#f59e0b\"/>"
               "<text x=\"%d\" y=\"%d\" font-size=\"12\" fill=\"#374151\">快重传/快恢复</text>\n",
            ML + 210, H - 34, ML + 220, H - 30);
    fprintf(f, "</svg>\n");
    fclose(f);
    printf("  cwnd 曲线已写入 %s\n", path);
}

int main(void)
{
    rudp_lab_t *clean = NULL;
    rudp_lab_t *lossy = NULL;

    MAKE_DIR("out");

    printf("计算机网络实验：UDP 之上的可靠传输（408 课程项目）\n");
    printf("============================================================\n");
    printf("%-12s %7s %6s %8s %6s %10s %8s %12s %9s\n",
           "场景", "字节", "校验", "重传", "超时", "SRTT(s)", "RTO(s)", "cwnd峰值", "用时(s)");
    printf("------------------------------------------------------------\n");

    run_case("无损伤", 0.0, 0.0, 0.0, 0.0, 20 * 1024, &clean);
    run_case("10%丢包", 0.10, 0.0, 0.0, 0.0, 20 * 1024, NULL);
    run_case("30%丢包", 0.30, 0.0, 0.0, 0.0, 10 * 1024, &lossy);
    run_case("乱序+重复", 0.05, 0.20, 0.10, 0.02, 8 * 1024, NULL);

    if (clean) {
        printf("\n【无损伤场景】状态机轨迹（三次握手 + 四次挥手）\n");
        print_states("客户端", clean->client);
        print_states("服务端", clean->server);
        rudp_lab_free(clean);
    }

    if (lossy) {
        printf("\n【30%% 丢包场景】窗口演化统计\n");
        printf("  采样点 %d 个，超时 %d 次，快重传 %d 次，RTT 采样 %u 次\n",
               lossy->client->cc.nsamples, lossy->client->cc.timeouts,
               lossy->client->cc.fast_retransmits, lossy->client->stats.rtt_samples);
        write_csv("out/cwnd_loss30.csv", lossy->client);
        write_svg("out/cwnd_loss30.svg", lossy->client,
                  "cwnd 演化（30% 丢包，MSS=500B）");
        rudp_lab_free(lossy);
    }
    printf("\n提示：out/cwnd_loss30.svg 可直接用浏览器打开，用于实验报告截图。\n");
    return 0;
}