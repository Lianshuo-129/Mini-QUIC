/* 报文首部编解码与校验和：对应 TCP 首部字段的字节级实现。 */
#include "reliable_transport.h"

#include <stdio.h>
#include <string.h>

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)((v >> 16) & 0xFF);
    p[2] = (uint8_t)((v >> 8) & 0xFF);
    p[3] = (uint8_t)(v & 0xFF);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint32_t get32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

uint16_t rudp_checksum(const uint8_t *data, size_t len)
{
    uint32_t sum = 0;
    size_t i;

    /* 每 16 位一组求和，字节序按网络序（大端）解释 */
    for (i = 0; i + 1 < len; i += 2)
        sum += ((uint32_t)data[i] << 8) | data[i + 1];
    if (i < len) /* 奇数长度补一个 0 字节 */
        sum += (uint32_t)data[i] << 8;

    /* 进位回卷 */
    while (sum >> 16)
        sum = (sum & 0xFFFF) + (sum >> 16);

    return (uint16_t)(~sum & 0xFFFF);
}

size_t rudp_encode(const rudp_seg_t *seg, uint8_t *out, size_t cap)
{
    size_t total;
    uint16_t sum;

    if (seg->len > RUDP_MAX_PAYLOAD)
        return 0;
    total = (size_t)RUDP_HEADER_LEN + seg->len;
    if (cap < total)
        return 0;

    put16(out + 0, seg->sport);
    put16(out + 2, seg->dport);
    put32(out + 4, seg->seq);
    put32(out + 8, seg->ack);
    out[12] = (uint8_t)((RUDP_HEADER_LEN / 4) << 4); /* 数据偏移 = 5，单位 4 字节 */
    out[13] = seg->flags;
    put16(out + 14, seg->window);
    put16(out + 16, 0);                              /* 校验和位置先置零 */
    put16(out + 18, seg->urg);

    if (seg->len > 0)
        memcpy(out + RUDP_HEADER_LEN, seg->payload, seg->len);

    sum = rudp_checksum(out, total);
    put16(out + 16, sum);

    return total;
}

int rudp_decode(const uint8_t *buf, size_t len, rudp_seg_t *out)
{
    uint8_t tmp[RUDP_HEADER_LEN + RUDP_MAX_PAYLOAD];
    uint16_t csum;
    size_t total;

    if (len < RUDP_HEADER_LEN)
        return -1;
    if (len > sizeof(tmp))
        return -1;

    /* 数据偏移必须为 5（20 字节固定首部） */
    if ((buf[12] >> 4) != (RUDP_HEADER_LEN / 4))
        return -1;

    csum = get16(buf + 16);
    memcpy(tmp, buf, len);
    tmp[16] = 0;
    tmp[17] = 0;
    if (rudp_checksum(tmp, len) != csum)
        return -1; /* 校验和错 → 直接丢弃，交由超时/重复 ACK 触发重传 */

    memset(out, 0, sizeof(*out));
    out->sport = get16(buf + 0);
    out->dport = get16(buf + 2);
    out->seq = get32(buf + 4);
    out->ack = get32(buf + 8);
    out->data_off = (uint8_t)(buf[12] >> 4);
    out->flags = buf[13];
    out->window = get16(buf + 14);
    out->checksum = csum;
    out->urg = get16(buf + 18);

    total = len - RUDP_HEADER_LEN;
    if (total > RUDP_MAX_PAYLOAD)
        return -1;
    out->len = (uint16_t)total;
    if (total > 0)
        memcpy(out->payload, buf + RUDP_HEADER_LEN, total);

    return 0;
}

const char *rudp_flags_str(uint8_t flags, char *buf, size_t cap)
{
    static const struct { uint8_t bit; const char *name; } table[] = {
        { RUDP_URG, "URG" }, { RUDP_ACK, "ACK" }, { RUDP_PSH, "PSH" },
        { RUDP_RST, "RST" }, { RUDP_SYN, "SYN" }, { RUDP_FIN, "FIN" },
    };
    size_t used = 0;
    int i;

    if (cap == 0)
        return buf;
    buf[0] = '\0';
    for (i = 0; i < (int)(sizeof(table) / sizeof(table[0])); i++) {
        if (!(flags & table[i].bit))
            continue;
        if (used && used + 2 < cap) {
            buf[used++] = '|';
            buf[used] = '\0';
        }
        if (used + strlen(table[i].name) + 1 < cap) {
            strcpy(buf + used, table[i].name);
            used += strlen(table[i].name);
        }
    }
    if (used == 0 && cap >= 5)
        strcpy(buf, "NONE");
    return buf;
}