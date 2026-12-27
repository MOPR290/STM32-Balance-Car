/* ESP-NOW-LiDAR rc1 endpoint, no motor or peripheral dependencies. */
#ifndef BALANCE_LC_H
#define BALANCE_LC_H
#include <stdint.h>
#include <string.h>

typedef struct { uint8_t bytes[12]; } LCFrame;
typedef struct { LCFrame frame; uint8_t used; } LCParser;
typedef struct {
    uint32_t seq, updated;
    int8_t speed, turn;
    uint8_t synced;
} LCTarget;

static inline uint16_t LC_CRC(const uint8_t *p) {
    uint16_t crc=0xffffu;
    for (unsigned i=0;i<10;i++) {
        crc ^= (uint16_t)p[i]<<8;
        for (unsigned bit=0;bit<8;bit++)
            crc=(uint16_t)((crc<<1)^((crc&0x8000u)?0x1021u:0u));
    }
    return crc;
}

static inline int LC_Valid(const LCFrame *f) {
    const uint8_t *p=f->bytes;
    int s=(int8_t)p[7], t=(int8_t)p[8];
    return p[0]=='L' && p[1]=='C' && p[2]==1 && !p[9] &&
        s>=-100 && s<=100 && t>=-100 && t<=100 &&
        LC_CRC(p)==(uint16_t)(p[10]|p[11]<<8);
}

/* Preserve the accepted request sequence. Type 5 is never a motion acknowledgement. */
static inline int8_t LC_Quantize(float v) {
    return v>=127 ? 127 : v<=-127 ? -127 : (int8_t)(v+(v<0 ? -0.5f : 0.5f));
}
static inline LCFrame LC_Odom(LCFrame f,float mm_s,float yaw_rad_s,float pitch_deg) {
    uint8_t *p=f.bytes;
    p[2]=5;
    p[7]=(uint8_t)LC_Quantize(mm_s*0.5f);
    p[8]=(uint8_t)LC_Quantize(yaw_rad_s*50.0f);
    p[9]=(uint8_t)LC_Quantize(pitch_deg*2.0f);
    uint16_t crc=LC_CRC(p);
    p[10]=(uint8_t)crc; p[11]=(uint8_t)(crc>>8);
    return f;
}

static inline int LC_Feed(LCParser *rx,uint8_t byte,LCFrame *out) {
    uint8_t *p=rx->frame.bytes;
    if (!rx->used && byte!='L') return 0;
    p[rx->used++]=byte;
    if (rx->used==2 && byte!='C') { rx->used=(byte=='L'); return 0; }
    if (rx->used<12) return 0;
    rx->used=0;
    if (LC_Valid(&rx->frame)) { *out=rx->frame; return 1; }
    for (unsigned k=1;k<12;k++) {
        if (p[k]=='L' && (k==11 || p[k+1]=='C')) {
            rx->used=12-k;
            memmove(p,p+k,rx->used);
            break;
        }
    }
    return 0;
}

static inline void LC_Stop(LCTarget *t) {
    t->speed=0; t->turn=0; t->synced=0;
}

static inline void LC_Guard(LCTarget *t,uint32_t now,int ready,int clear) {
    if (!ready || (t->speed && !clear) || now-t->updated>=250u) LC_Stop(t);
}

static inline int LC_Accept(LCTarget *t,LCFrame *f,uint32_t now,
                            uint32_t received,int ready,int clear) {
    LC_Guard(t,now,ready,clear);
    if (!LC_Valid(f) || now-received>75u) return 0;
    uint8_t *p=f->bytes;
    int8_t speed=(int8_t)p[7],turn=(int8_t)p[8];
    uint32_t seq=(uint32_t)p[3]|((uint32_t)p[4]<<8)|
                 ((uint32_t)p[5]<<16)|((uint32_t)p[6]<<24);
    if (!ready || (speed && !clear)) { LC_Stop(t); return 0; }
    if ((speed || turn) && (!t->synced || seq==t->seq || seq-t->seq>=0x80000000u)) return 0;
    t->synced=1; t->seq=seq; t->updated=received; t->speed=speed; t->turn=turn;
    p[2]=3;
    uint16_t crc=LC_CRC(p);
    p[10]=(uint8_t)crc; p[11]=(uint8_t)(crc>>8);
    return 1;
}
#endif
