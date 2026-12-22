/*
 * dma.c - 12-channel DMA controller (DS 2.5).
 *
 * Model: at most one bus transfer per clk_sys cycle, channels served
 * round-robin (high-priority channels first).  A transfer is a read followed
 * by a write within the same cycle.  DREQ pacing is evaluated immediately
 * before each transfer, so FIFO levels never overflow.
 */
#include "rp2040.h"
#include <string.h>

#define CTRL_EN          (1u << 0)
#define CTRL_HIGH_PRIO   (1u << 1)
#define CTRL_SIZE(c)     (((c) >> 2) & 3)
#define CTRL_INCR_READ   (1u << 4)
#define CTRL_INCR_WRITE  (1u << 5)
#define CTRL_RING_SIZE(c) (((c) >> 6) & 15)
#define CTRL_RING_SEL    (1u << 10)
#define CTRL_CHAIN_TO(c) (((c) >> 11) & 15)
#define CTRL_TREQ(c)     (((c) >> 15) & 63)
#define CTRL_IRQ_QUIET   (1u << 21)
#define CTRL_BSWAP       (1u << 22)
#define CTRL_SNIFF_EN    (1u << 23)
#define CTRL_BUSY        (1u << 24)
#define CTRL_WRITE_ERR   (1u << 29)
#define CTRL_READ_ERR    (1u << 30)
#define CTRL_AHB_ERR     (1u << 31)

void dma_reset(rp2040_t *sys)
{
    memset(&sys->dma, 0, sizeof sys->dma);
    sys->dma_busy = false;
    for (int i = 0; i < 12; i++) sys->dma.ch[i].ctrl = (uint32_t)i << 11;   /* CHAIN_TO = self */
}

bool dma_active(const rp2040_t *sys)
{
    for (int i = 0; i < 12; i++) if (sys->dma.ch[i].busy) return true;
    return false;
}

static void refresh_busy(rp2040_t *sys) { sys->dma_busy = dma_active(sys); }

static void trigger(rp2040_t *sys, int n)
{
    dma_ch_t *ch = &sys->dma.ch[n];
    if (!(ch->ctrl & CTRL_EN)) return;
    ch->trans_count = ch->trans_count_reload;
    ch->busy = ch->trans_count != 0;
    if (ch->busy) sys->dma_busy = true;
    if (!ch->busy) {
        /* zero-length transfer completes immediately */
        if (!(ch->ctrl & CTRL_IRQ_QUIET)) sys->dma.intr |= 1u << n;
        sys->irq_dirty = true;
    }
}

/* DREQ sources (DS 2.5.3.1) */
static bool dreq_ready(rp2040_t *sys, uint32_t treq)
{
    if (treq <= 0x07) return pio_dreq(sys, 0, (int)treq);
    if (treq <= 0x0f) return pio_dreq(sys, 1, (int)(treq - 8));
    switch (treq) {
    case 0x14: return uart_dreq(sys, 0, false);
    case 0x15: return uart_dreq(sys, 0, true);
    case 0x16: return uart_dreq(sys, 1, false);
    case 0x17: return uart_dreq(sys, 1, true);
    case 0x10: return spi_dreq(sys, 0, false);
    case 0x11: return spi_dreq(sys, 0, true);
    case 0x12: return spi_dreq(sys, 1, false);
    case 0x13: return spi_dreq(sys, 1, true);
    case 0x20: return i2c_dreq(sys, 0, false);
    case 0x21: return i2c_dreq(sys, 0, true);
    case 0x22: return i2c_dreq(sys, 1, false);
    case 0x23: return i2c_dreq(sys, 1, true);
    case 0x24: return adc_dreq(sys);
    case 0x3f: return true;                   /* permanent request */
    default:
        if ((treq >= 0x3b && treq <= 0x3e) || (treq >= 0x18 && treq <= 0x1f))
            return sys->dma.credit[treq] > 0;  /* pulse DREQs: pacing timers, PWM wrap */
        if (treq == 0x25) return sys->xip.stream_ctr > 0;   /* XIP_STREAM */
        return false;
    }
}

static uint32_t ring_wrap(uint32_t addr, uint32_t base, uint32_t ring)
{
    if (!ring) return addr;
    uint32_t m = (1u << ring) - 1;
    return (base & ~m) | (addr & m);
}

static void sniff(dma_t *d, uint32_t v, uint32_t size);

static void do_transfer(rp2040_t *sys, int n)
{
    dma_t *d = &sys->dma;
    dma_ch_t *ch = &d->ch[n];
    uint32_t size = 1u << CTRL_SIZE(ch->ctrl);
    uint32_t v = 0;
    if (!bus_read(sys, -1, ch->read_addr, (int)size, &v)) {
        ch->ctrl |= CTRL_READ_ERR; ch->busy = false; ch->ctrl &= ~CTRL_EN; return;
    }
    if (ch->ctrl & CTRL_BSWAP) {
        if (size == 4) v = __builtin_bswap32(v);
        else if (size == 2) v = ((v & 0xff) << 8) | ((v >> 8) & 0xff);
    }
    if ((ch->ctrl & CTRL_SNIFF_EN) && (d->sniff_ctrl & 1) && ((d->sniff_ctrl >> 1) & 15) == (uint32_t)n)
        sniff(d, v, size);
    if (!bus_write(sys, -1, ch->write_addr, (int)size, v)) {
        ch->ctrl |= CTRL_WRITE_ERR; ch->busy = false; ch->ctrl &= ~CTRL_EN; return;
    }
    uint32_t ring = CTRL_RING_SIZE(ch->ctrl);
    if (ch->ctrl & CTRL_INCR_READ) {
        uint32_t na = ch->read_addr + size;
        ch->read_addr = (ch->ctrl & CTRL_RING_SEL) ? na : ring_wrap(na, ch->read_addr, ring);
    }
    if (ch->ctrl & CTRL_INCR_WRITE) {
        uint32_t na = ch->write_addr + size;
        ch->write_addr = (ch->ctrl & CTRL_RING_SEL) ? ring_wrap(na, ch->write_addr, ring) : na;
    }
    if (--ch->trans_count == 0) {
        ch->busy = false;
        if (!(ch->ctrl & CTRL_IRQ_QUIET)) { d->intr |= 1u << n; sys->irq_dirty = true; }
        int chain = (int)CTRL_CHAIN_TO(ch->ctrl);
        if (chain != n && chain < 12) trigger(sys, chain);
    }
}

/* one CRC step over the byte b (MSB-first register) */
static uint32_t crc_byte(uint32_t crc, uint8_t b, int width, bool rev)
{
    if (rev) { uint8_t r = 0; for (int i = 0; i < 8; i++) r |= (uint8_t)(((b >> i) & 1) << (7 - i)); b = r; }
    if (width == 32) {
        crc ^= (uint32_t)b << 24;
        for (int k = 0; k < 8; k++) crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04c11db7u : crc << 1;
    } else {
        crc ^= (uint32_t)b << 8;
        for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
        crc &= 0xffff;
    }
    return crc;
}

static void sniff(dma_t *d, uint32_t v, uint32_t size)
{
    uint32_t calc = (d->sniff_ctrl >> 5) & 15;
    if (d->sniff_ctrl & (1u << 9)) {                   /* SNIFF_CTRL.BSWAP */
        if (size == 4) v = __builtin_bswap32(v);
        else if (size == 2) v = ((v & 0xff) << 8) | ((v >> 8) & 0xff);
    }
    switch (calc) {
    case 0x0: case 0x1:
        for (uint32_t b = 0; b < size; b++) d->sniff_data = crc_byte(d->sniff_data, (uint8_t)(v >> (8 * b)), 32, calc == 1);
        break;
    case 0x2: case 0x3:
        for (uint32_t b = 0; b < size; b++) d->sniff_data = crc_byte(d->sniff_data, (uint8_t)(v >> (8 * b)), 16, calc == 3);
        break;
    case 0xe: {                                         /* XOR reduction: odd parity */
        uint32_t m = size == 4 ? v : v & ((1u << (8 * size)) - 1);
        d->sniff_data = (d->sniff_data ^ (uint32_t)__builtin_popcount(m)) & 1;
        break;
    }
    case 0xf: d->sniff_data += v; break;
    default: break;
    }
}

static uint32_t sniff_out(const dma_t *d)
{
    uint32_t v = d->sniff_data;
    if (d->sniff_ctrl & (1u << 10)) {                  /* OUT_REV */
        uint32_t r = 0; for (int i = 0; i < 32; i++) r |= ((v >> i) & 1) << (31 - i); v = r;
    }
    if (d->sniff_ctrl & (1u << 11)) v = ~v;            /* OUT_INV */
    return v;
}

/* pulse DREQ generators run every clk_sys cycle */
static void tick_pacers(rp2040_t *sys)
{
    dma_t *d = &sys->dma;
    for (int t = 0; t < 4; t++) {
        uint32_t x = d->timer[t] >> 16, y = d->timer[t] & 0xffff;
        if (!x || !y) continue;
        d->timer_acc[t] += x;
        if (d->timer_acc[t] >= y) { d->timer_acc[t] -= y; if (d->credit[0x3b + t] < 63) d->credit[0x3b + t]++; }
    }
}

/* a wrap pulse is counted by channels that are waiting on it */
void dma_pwm_wrap(rp2040_t *sys, int slice)
{
    if (!sys->dma_busy) return;
    for (int n = 0; n < 12; n++) {
        dma_ch_t *ch = &sys->dma.ch[n];
        if (ch->busy && CTRL_TREQ(ch->ctrl) == (uint32_t)(0x18 + slice)) {
            if (sys->dma.credit[0x18 + slice] < 63) sys->dma.credit[0x18 + slice]++;
            return;
        }
    }
}

void dma_step(rp2040_t *sys)
{
    dma_t *d = &sys->dma;
    tick_pacers(sys);
    for (int pass = 0; pass < 2; pass++) {
        for (int k = 0; k < 12; k++) {
            int n = (d->rr + k) % 12;
            dma_ch_t *ch = &d->ch[n];
            if (!ch->busy || !(ch->ctrl & CTRL_EN)) continue;
            if (pass == 0 && !(ch->ctrl & CTRL_HIGH_PRIO)) continue;
            uint32_t treq = CTRL_TREQ(ch->ctrl);
            if (!dreq_ready(sys, treq)) continue;
            if (d->credit[treq]) d->credit[treq]--;
            do_transfer(sys, n);
            d->rr = (n + 1) % 12;
            if (!ch->busy) refresh_busy(sys);
            return;
        }
    }
}

bool dma_irq(rp2040_t *sys, int line)
{
    return ((sys->dma.intr | sys->dma.intf[line]) & sys->dma.inte[line]) != 0;
}

uint32_t dma_read(rp2040_t *sys, uint32_t off)
{
    dma_t *d = &sys->dma;
    if (off < 0x300) {
        dma_ch_t *ch = &d->ch[off >> 6];
        uint32_t ctrl = (ch->ctrl & ~CTRL_BUSY) | (ch->busy ? CTRL_BUSY : 0);
        if (ctrl & (CTRL_READ_ERR | CTRL_WRITE_ERR)) ctrl |= CTRL_AHB_ERR;
        switch (off & 0x3f) {
        case 0x00: case 0x14: case 0x28: case 0x3c: return ch->read_addr;
        case 0x04: case 0x18: case 0x34: case 0x2c: return ch->write_addr;
        case 0x08: case 0x1c: case 0x24: case 0x38: return ch->trans_count;
        default: return ctrl;
        }
    }
    switch (off) {
    case 0x400: return d->intr;
    case 0x404: return d->inte[0];
    case 0x408: return d->intf[0];
    case 0x40c: return (d->intr | d->intf[0]) & d->inte[0];
    case 0x414: return d->inte[1];
    case 0x418: return d->intf[1];
    case 0x41c: return (d->intr | d->intf[1]) & d->inte[1];
    case 0x420: case 0x424: case 0x428: case 0x42c: return d->timer[(off - 0x420) >> 2];
    case 0x434: return d->sniff_ctrl;
    case 0x438: return sniff_out(d);
    case 0x448: return 12;                                   /* N_CHANNELS */
    default:
        if (off >= 0x800 && off < 0xb00) {                   /* debug: CTDREQ / TCR */
            dma_ch_t *ch = &d->ch[(off - 0x800) >> 6];
            return (off & 0x3f) == 4 ? ch->trans_count_reload : 0;
        }
        return 0;
    }
}

void dma_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    dma_t *d = &sys->dma;
    sys->irq_dirty = true;
    if (off < 0x300) {
        int n = (int)(off >> 6);
        dma_ch_t *ch = &d->ch[n];
        bool trig = false;
        switch (off & 0x3f) {
        case 0x00: case 0x14: case 0x28: ch->read_addr = v; break;
        case 0x3c: ch->read_addr = v; trig = true; break;
        case 0x04: case 0x18: case 0x34: ch->write_addr = v; break;
        case 0x2c: ch->write_addr = v; trig = true; break;
        case 0x08: case 0x24: case 0x38: ch->trans_count_reload = v; break;
        case 0x1c: ch->trans_count_reload = v; trig = true; break;
        case 0x0c: ch->ctrl = (ch->ctrl & ~0x00ffffffu) | (v & 0x00ffffffu);
                   if (v & (1u << 29)) ch->ctrl &= ~CTRL_WRITE_ERR;
                   if (v & (1u << 30)) ch->ctrl &= ~CTRL_READ_ERR;
                   trig = true; break;
        default:   ch->ctrl = (ch->ctrl & ~0x00ffffffu) | (v & 0x00ffffffu);
                   if ((off & 0x3f) == 0x10 || (off & 0x3f) == 0x20 || (off & 0x3f) == 0x30) {
                       if (v & (1u << 29)) ch->ctrl &= ~CTRL_WRITE_ERR;   /* W1C on every CTRL alias */
                       if (v & (1u << 30)) ch->ctrl &= ~CTRL_READ_ERR;
                   }
                   break;
        }
        /* a trigger write with value 0 to a non-CTRL trigger alias is a null trigger */
        if (trig && ((off & 0x3f) == 0x0c || v != 0)) trigger(sys, n);
        return;
    }
    switch (off) {
    case 0x400: d->intr &= ~v; break;
    case 0x404: d->inte[0] = v & 0xfff; break;
    case 0x408: d->intf[0] = v & 0xfff; break;
    case 0x40c: d->intr &= ~v; break;
    case 0x414: d->inte[1] = v & 0xfff; break;
    case 0x418: d->intf[1] = v & 0xfff; break;
    case 0x41c: d->intr &= ~v; break;
    case 0x420: case 0x424: case 0x428: case 0x42c: d->timer[(off - 0x420) >> 2] = v; break;
    case 0x430:                                               /* MULTI_CHAN_TRIGGER */
        for (int n = 0; n < 12; n++) if (v >> n & 1) trigger(sys, n);
        break;
    case 0x434: d->sniff_ctrl = v; break;
    case 0x438: d->sniff_data = v; break;
    case 0x444:                                               /* CHAN_ABORT */
        for (int n = 0; n < 12; n++) if (v >> n & 1) { d->ch[n].busy = false; d->ch[n].trans_count = 0; }
        refresh_busy(sys);
        break;
    default: break;
    }
}
