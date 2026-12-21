/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NTN_LINK_H
#define NTN_LINK_H
#include <string.h>
/* Matched MCU/BT firmware only. HDLC escaping keeps DATA opaque even when
 * the payload contains a complete, otherwise valid management packet. */
#define NTNL_VERSION 1U
#define NTNL_DATA 1U
#define NTNL_INFO 16U
#define NTNL_SET_NAME 17U
#define NTNL_INFO_EXT 18U
#define NTNL_BRIDGE_SYNC 19U
#define NTNL_REPLY 144U
#define NTNL_BRIDGE_ACK 147U
#define NTNL_BRIDGE_SYNC_LEN 8U
/* Bridge -> MCU NTNL_BRIDGE_SYNC flags (payload byte 0). */
#define NTNL_SYNC_FLAG_CONN_OPEN    0x01U
#define NTNL_SYNC_FLAG_RESET_STREAM 0x02U
#define NTNL_SYNC_FLAG_PROTO_V2     0x04U
/* MCU -> Bridge NTNL_BRIDGE_ACK flags (payload byte 0). */
#define NTNL_ACK_FLAG_REQUEST_SYNC  0x01U
#define NTNL_ACK_FLAG_SYNC_OK       0x02U
#define NTNL_ACK_FLAG_CONN_OPEN     0x04U
#define NTNL_ACK_FLAG_PROTO_V2      0x08U
#define NTNL_MAX_PAYLOAD 128U
#define NTNL_RAW_MAX (NTNL_MAX_PAYLOAD + 8U)
#define NTNL_WIRE_MAX (NTNL_RAW_MAX * 2U + 2U)
typedef struct {
    unsigned char raw[NTNL_RAW_MAX];
    unsigned short used;
    unsigned char started, escaped, discard;
    unsigned long good, errors;
} ntnl_decoder;
typedef void (*ntnl_receiver)(unsigned char, unsigned short,
                              const unsigned char *, unsigned short);
static __inline unsigned short ntnl_crc(const unsigned char *p, unsigned n) {
    unsigned short crc = 0xffffU;
    unsigned i;
    while (n--) {
        crc ^= (unsigned short)*p++ << 8;
        for (i=0;i<8;i++) crc=(crc&0x8000U)?(unsigned short)((crc<<1)^0x1021U):(unsigned short)(crc<<1);
    }
    return crc;
}
static __inline unsigned ntnl_encode(unsigned char kind, unsigned short id,
        const unsigned char *payload, unsigned short len, unsigned char *out) {
    unsigned char raw[NTNL_RAW_MAX];
    unsigned i, pos=0;
    unsigned short crc;
    if (len>NTNL_MAX_PAYLOAD || (len && !payload)) return 0;
    raw[0]=NTNL_VERSION;raw[1]=kind;raw[2]=(unsigned char)(id>>8);raw[3]=(unsigned char)id;
    raw[4]=(unsigned char)(len>>8);raw[5]=(unsigned char)len;
    if (len) memcpy(raw+6,payload,len);
    crc=ntnl_crc(raw,len+6U);raw[len+6U]=(unsigned char)(crc>>8);raw[len+7U]=(unsigned char)crc;
    out[pos++]=0x7e;
    for (i=0;i<len+8U;i++) {
        if (raw[i]==0x7e || raw[i]==0x7d) {out[pos++]=0x7d;out[pos++]=raw[i]^0x20;}
        else out[pos++]=raw[i];
    }
    out[pos++]=0x7e;return pos;
}
static __inline void ntnl_expire(ntnl_decoder *d) {
    if (d->used || d->escaped || d->discard) d->errors++;
    d->used=0;d->escaped=0;d->discard=0;d->started=0;
}
static __inline void ntnl_feed(ntnl_decoder *d, const unsigned char *p, unsigned n,
                       ntnl_receiver receive) {
    while (n--) {
        unsigned char ch=*p++;
        if (ch==0x7e) {
            if (d->started && (d->used || d->discard || d->escaped)) {
                unsigned short len=d->used>=6U ? (unsigned short)((d->raw[4]<<8)|d->raw[5]) : 0;
                if (!d->discard && !d->escaped && d->used>=8U &&
                    d->raw[0]==NTNL_VERSION && len<=NTNL_MAX_PAYLOAD && d->used==len+8U &&
                    ntnl_crc(d->raw,len+6U)==(unsigned short)((d->raw[len+6U]<<8)|d->raw[len+7U])) {
                    d->good++;receive(d->raw[1],(unsigned short)((d->raw[2]<<8)|d->raw[3]),d->raw+6,len);
                } else d->errors++;
            }
            d->used=0;d->escaped=0;d->discard=0;d->started=1;continue;
        }
        if (!d->started || d->discard) continue;
        if (d->escaped) {
            if (ch!=0x5e && ch!=0x5d) {d->discard=1;continue;}
            ch^=0x20;d->escaped=0;
        } else if (ch==0x7d) {d->escaped=1;continue;}
        if (d->used>=NTNL_RAW_MAX) {d->discard=1;continue;}
        d->raw[d->used++]=ch;
    }
}
/* 8-byte BRIDGE_SYNC / BRIDGE_ACK payload:
 *   [0]    flags    (NTNL_SYNC_FLAG_* / NTNL_ACK_FLAG_*)
 *   [1..4] boot_id  (big-endian u32, non-zero for active bridge session)
 *   [5..6] conn_seq (big-endian u16, 0 when disconnected)
 *   [7]    sync_seq (u8 monotonic transaction id, 1..255; distinguishes resync from retransmit) */
static __inline unsigned ntnl_encode_bridge_sync_payload(
        unsigned char flags, unsigned long boot_id,
        unsigned short conn_seq, unsigned char sync_seq,
        unsigned char out[NTNL_BRIDGE_SYNC_LEN]) {
    out[0] = flags;
    out[1] = (unsigned char)((boot_id >> 24) & 0xFFU);
    out[2] = (unsigned char)((boot_id >> 16) & 0xFFU);
    out[3] = (unsigned char)((boot_id >> 8) & 0xFFU);
    out[4] = (unsigned char)(boot_id & 0xFFU);
    out[5] = (unsigned char)((conn_seq >> 8) & 0xFFU);
    out[6] = (unsigned char)(conn_seq & 0xFFU);
    out[7] = sync_seq;
    return NTNL_BRIDGE_SYNC_LEN;
}
static __inline int ntnl_decode_bridge_sync_payload(
        const unsigned char *in, unsigned short len,
        unsigned char *flags, unsigned long *boot_id,
        unsigned short *conn_seq, unsigned char *sync_seq) {
    if (!in || len != NTNL_BRIDGE_SYNC_LEN) return 0;
    if (flags) *flags = in[0];
    if (boot_id) {
        *boot_id = ((unsigned long)in[1] << 24) |
                   ((unsigned long)in[2] << 16) |
                   ((unsigned long)in[3] << 8) |
                   ((unsigned long)in[4]);
    }
    if (conn_seq) {
        *conn_seq = (unsigned short)(((unsigned short)in[5] << 8) |
                                     (unsigned short)in[6]);
    }
    if (sync_seq) *sync_seq = in[7];
    return 1;
}
#endif
