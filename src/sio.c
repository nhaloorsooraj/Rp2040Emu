/*
 * sio.c - Single-cycle IO block (DS 2.3.1): CPUID, GPIO registers, inter-core
 * FIFOs, hardware spinlocks, integer dividers and interpolators.
 */
#include "rp2040.h"
#include <string.h>

void sio_reset(rp2040_t *sys)
{
    memset(&sys->sio, 0, sizeof sys->sio);
}

/* ---------------- FIFOs ------------------------------------------------- */
bool sio_fifo_push(rp2040_t *sys, int to_core, uint32_t v)
{
    sio_t *s = &sys->sio;
    if (s->fifo_cnt[to_core] >= 8) { s->fifo_wof[to_core ^ 1] = true; sys->irq_dirty = true; return false; }
    s->fifo[to_core][(s->fifo_rd[to_core] + s->fifo_cnt[to_core]) & 7] = v;
    s->fifo_cnt[to_core]++;
    sys->irq_dirty = true;
    return true;
}

bool sio_fifo_pop(rp2040_t *sys, int core, uint32_t *v)
{
    sio_t *s = &sys->sio;
    if (!s->fifo_cnt[core]) return false;
    *v = s->fifo[core][s->fifo_rd[core]];
    s->fifo_rd[core] = (s->fifo_rd[core] + 1) & 7;
    s->fifo_cnt[core]--;
    sys->irq_dirty = true;
    return true;
}

bool sio_irq(rp2040_t *sys, int core)
{
    sio_t *s = &sys->sio;
    return s->fifo_cnt[core] || s->fifo_wof[core] || s->fifo_roe[core];
}

/* ---------------- Interpolator (DS 2.3.1.6) ---------------------------- */
#define CTRL_SHIFT(c)     ((c) & 0x1f)
#define CTRL_MASK_LSB(c)  (((c) >> 5) & 0x1f)
#define CTRL_MASK_MSB(c)  (((c) >> 10) & 0x1f)
#define CTRL_SIGNED(c)    (((c) >> 15) & 1)
#define CTRL_CROSS_IN(c)  (((c) >> 16) & 1)
#define CTRL_CROSS_RES(c) (((c) >> 17) & 1)
#define CTRL_ADD_RAW(c)   (((c) >> 18) & 1)
#define CTRL_FORCE_MSB(c) (((c) >> 19) & 3)
#define CTRL_BLEND(c)     (((c) >> 21) & 1)
#define CTRL_CLAMP(c)     (((c) >> 22) & 1)

typedef struct { uint32_t result[3], smallres[2], bus[3]; } interp_out_t;

static void interp_eval(const interp_t *it, int num, interp_out_t *o)
{
    uint32_t sm[2];
    for (int l = 0; l < 2; l++) {
        uint32_t c = it->ctrl[l];
        uint32_t in = it->accum[CTRL_CROSS_IN(c) ? 1 - l : l];
        uint32_t sh = CTRL_SHIFT(c);
        uint32_t x = in >> sh;                    /* logical shift right */
        uint32_t lsb = CTRL_MASK_LSB(c), msb = CTRL_MASK_MSB(c);
        uint32_t mask = (msb >= 31 ? 0xffffffffu : ((1u << (msb + 1)) - 1)) & ~((1u << lsb) - 1);
        x &= mask;
        if (CTRL_SIGNED(c) && msb < 31 && (x >> msb & 1)) x |= ~((1u << (msb + 1)) - 1);
        sm[l] = x;
    }
    uint32_t c0 = it->ctrl[0], c1 = it->ctrl[1];
    uint32_t add0 = CTRL_ADD_RAW(c0) ? it->accum[CTRL_CROSS_IN(c0) ? 1 : 0] : sm[0];
    uint32_t add1 = CTRL_ADD_RAW(c1) ? it->accum[CTRL_CROSS_IN(c1) ? 0 : 1] : sm[1];
    o->result[0] = it->base[0] + add0;
    o->result[1] = it->base[1] + add1;
    o->result[2] = it->base[2] + sm[0] + sm[1];
    if (CTRL_BLEND(c0)) {
        /* lane 1 result is a linear blend of base0..base1 by lane0 low byte */
        uint32_t alpha = sm[1] & 0xff;
        int64_t b0 = CTRL_SIGNED(c1) ? (int64_t)(int32_t)it->base[0] : (int64_t)it->base[0];
        int64_t b1 = CTRL_SIGNED(c1) ? (int64_t)(int32_t)it->base[1] : (int64_t)it->base[1];
        o->result[1] = (uint32_t)(b0 + (((b1 - b0) * (int64_t)alpha) >> 8));
        o->result[0] = alpha;                     /* BASE0 not added: 8 LSBs of lane 1 */
        o->result[2] = it->base[2] + sm[0];
    }
    if (num == 1 && CTRL_CLAMP(c0)) {
        int32_t v = (int32_t)sm[0];
        int32_t lo = (int32_t)it->base[0], hi = (int32_t)it->base[1];
        if (CTRL_SIGNED(c0)) { if (v < lo) v = lo; if (v > hi) v = hi; }
        else { if ((uint32_t)v < (uint32_t)lo) v = lo; if ((uint32_t)v > (uint32_t)hi) v = hi; }
        o->result[0] = (uint32_t)v;
    }
    /* FORCE_MSB is ORed into bits 29:28 of what the bus sees only */
    o->bus[0] = o->result[0] | (CTRL_FORCE_MSB(c0) << 28);
    o->bus[1] = o->result[1] | (CTRL_FORCE_MSB(c1) << 28);
    o->bus[2] = o->result[2];
    o->smallres[0] = sm[0]; o->smallres[1] = sm[1];
}

static uint32_t interp_read(interp_t *it, int num, uint32_t off)
{
    interp_out_t o;
    switch (off) {
    case 0x00: return it->accum[0];
    case 0x04: return it->accum[1];
    case 0x08: return it->base[0];
    case 0x0c: return it->base[1];
    case 0x10: return it->base[2];
    case 0x14: case 0x18: case 0x1c: {             /* POP_LANE0/1/FULL */
        interp_eval(it, num, &o);
        uint32_t v = o.bus[(off - 0x14) / 4];
        uint32_t c0 = it->ctrl[0], c1 = it->ctrl[1];
        uint32_t r0 = o.result[0], r1 = o.result[1];
        it->accum[0] = CTRL_CROSS_RES(c0) ? r1 : r0;
        it->accum[1] = CTRL_CROSS_RES(c1) ? r0 : r1;
        return v;
    }
    case 0x20: case 0x24: case 0x28:               /* PEEK_LANE0/1/FULL */
        interp_eval(it, num, &o);
        return o.bus[(off - 0x20) / 4];
    case 0x2c: {                                   /* CTRL_LANE0 with OVERF0/1/OVERF */
        uint32_t ov = 0;
        for (int l = 0; l < 2; l++) {
            uint32_t c = it->ctrl[l], msb = CTRL_MASK_MSB(c);
            uint32_t x = it->accum[l] >> CTRL_SHIFT(c);
            if (msb < 31 && (x >> (msb + 1))) ov |= 1u << (23 + l);
        }
        if (ov) ov |= 1u << 25;
        return it->ctrl[0] | ov;
    }
    case 0x30: return it->ctrl[1];
    case 0x34: case 0x38:                          /* ACCUMx_ADD read: raw shift+mask */
        interp_eval(it, num, &o);
        return o.smallres[(off - 0x34) / 4];
    case 0x3c: return it->base[0];
    default: return 0;
    }
}

static void interp_write(interp_t *it, uint32_t off, uint32_t v)
{
    switch (off) {
    case 0x00: it->accum[0] = v; break;
    case 0x04: it->accum[1] = v; break;
    case 0x08: it->base[0] = v; break;
    case 0x0c: it->base[1] = v; break;
    case 0x10: it->base[2] = v; break;
    case 0x2c: it->ctrl[0] = v & 0x007fffffu; break;
    case 0x30: it->ctrl[1] = v & 0x001fffffu; break;
    case 0x34: it->accum[0] += v & 0xffffff; break;
    case 0x38: it->accum[1] += v & 0xffffff; break;
    case 0x3c:                                     /* BASE_1AND0 */
        it->base[0] = (uint32_t)(int32_t)(int16_t)(v & 0xffff);
        it->base[1] = (uint32_t)(int32_t)(int16_t)(v >> 16);
        if (!CTRL_SIGNED(it->ctrl[0])) it->base[0] &= 0xffff;
        if (!CTRL_SIGNED(it->ctrl[1])) it->base[1] &= 0xffff;
        break;
    default: break;
    }
}

/* ---------------- Divider (DS 2.3.1.5) --------------------------------- */
static void div_compute(sio_t *s, int core, bool is_signed)
{
    uint32_t n = s->div[core].dividend, d = s->div[core].divisor;
    if (is_signed) {
        int32_t sn = (int32_t)n, sd = (int32_t)d;
        if (sd == 0) {                       /* DS: Q = (N<0 ? 1 : -1), R = N */
            s->div[core].quotient = sn < 0 ? 1u : 0xffffffffu;
            s->div[core].remainder = n;
        } else if (sn == INT32_MIN && sd == -1) {
            s->div[core].quotient = (uint32_t)INT32_MIN;
            s->div[core].remainder = 0;
        } else {
            s->div[core].quotient = (uint32_t)(sn / sd);
            s->div[core].remainder = (uint32_t)(sn % sd);
        }
    } else {
        if (d == 0) { s->div[core].quotient = 0xffffffffu; s->div[core].remainder = n; }
        else { s->div[core].quotient = n / d; s->div[core].remainder = n % d; }
    }
    s->div[core].dirty = true;
}

/* ---------------- register interface ----------------------------------- */
uint32_t sio_read(rp2040_t *sys, int core, uint32_t off)
{
    sio_t *s = &sys->sio;
    if (core < 0) core = 0;
    switch (off) {
    case 0x000: return (uint32_t)core;                       /* CPUID */
    case 0x004: {                                            /* GPIO_IN via 2-flop sync */
        gpio_update(sys);
        uint32_t byp = sys->ctl.syscfg[3];                   /* PROC_IN_SYNC_BYPASS */
        return (sys->gpio.in_d2 & ~byp) | (sys->gpio.in & byp);
    }
    case 0x008: return 0x3e;                                 /* GPIO_HI_IN: QSPI idle-high */
    case 0x010: return s->gpio_out;
    case 0x020: return s->gpio_oe;
    case 0x030: return s->gpio_hi_out;
    case 0x040: return s->gpio_hi_oe;
    case 0x050: {                                            /* FIFO_ST */
        uint32_t v = 0;
        if (s->fifo_cnt[core]) v |= 1;                       /* VLD */
        if (s->fifo_cnt[core ^ 1] < 8) v |= 2;               /* RDY */
        if (s->fifo_wof[core]) v |= 4;
        if (s->fifo_roe[core]) v |= 8;
        return v;
    }
    case 0x058: {                                            /* FIFO_RD */
        uint32_t v = 0;
        if (!sio_fifo_pop(sys, core, &v)) { s->fifo_roe[core] = true; sys->irq_dirty = true; }
        return v;
    }
    case 0x05c: return s->spinlock;                          /* SPINLOCK_ST */
    case 0x060: return s->div[core].dividend;
    case 0x064: return s->div[core].divisor;
    case 0x068: return s->div[core].dividend;
    case 0x06c: return s->div[core].divisor;
    case 0x070: s->div[core].dirty = false; return s->div[core].quotient;
    case 0x074: return s->div[core].remainder;
    case 0x078: return (sys->cycles >= s->div[core].ready_at ? 1u : 0u) | (s->div[core].dirty ? 2u : 0u);  /* DIV_CSR */
    default: break;
    }
    if (off >= 0x080 && off < 0x100) {
        int n = (int)((off - 0x80) >> 6);
        return interp_read(&s->interp[core][n], n, (off - 0x80) & 0x3f);
    }
    if (off >= 0x100 && off < 0x180) {                       /* SPINLOCKn */
        uint32_t bit = 1u << ((off - 0x100) >> 2);
        if (s->spinlock & bit) return 0;
        s->spinlock |= bit;
        return bit;
    }
    return 0;
}

void sio_write(rp2040_t *sys, int core, uint32_t off, uint32_t v)
{
    sio_t *s = &sys->sio;
    if (core < 0) core = 0;
    const uint32_t gm = (1u << NUM_GPIO) - 1;
    switch (off) {
    case 0x010: s->gpio_out = v & gm; break;
    case 0x014: s->gpio_out |= v & gm; break;
    case 0x018: s->gpio_out &= ~v; break;
    case 0x01c: s->gpio_out ^= v & gm; break;
    case 0x020: s->gpio_oe = v & gm; break;
    case 0x024: s->gpio_oe |= v & gm; break;
    case 0x028: s->gpio_oe &= ~v; break;
    case 0x02c: s->gpio_oe ^= v & gm; break;
    case 0x030: s->gpio_hi_out = v & 0x3f; return;
    case 0x034: s->gpio_hi_out |= v & 0x3f; return;
    case 0x038: s->gpio_hi_out &= ~v; return;
    case 0x03c: s->gpio_hi_out ^= v & 0x3f; return;
    case 0x040: s->gpio_hi_oe = v & 0x3f; return;
    case 0x044: s->gpio_hi_oe |= v & 0x3f; return;
    case 0x048: s->gpio_hi_oe &= ~v; return;
    case 0x04c: s->gpio_hi_oe ^= v & 0x3f; return;
    case 0x050:                                              /* FIFO_ST: clear sticky */
        s->fifo_wof[core] = false; s->fifo_roe[core] = false; sys->irq_dirty = true; return;
    case 0x054: sio_fifo_push(sys, core ^ 1, v); return;     /* FIFO_WR */
    case 0x060: s->div[core].dividend = v; div_compute(s, core, false); s->div[core].ready_at = sys->cycles + 8; return;
    case 0x064: s->div[core].divisor = v;  div_compute(s, core, false); s->div[core].ready_at = sys->cycles + 8; return;
    case 0x068: s->div[core].dividend = v; div_compute(s, core, true);  s->div[core].ready_at = sys->cycles + 8; return;
    case 0x06c: s->div[core].divisor = v;  div_compute(s, core, true);  s->div[core].ready_at = sys->cycles + 8; return;
    case 0x070: s->div[core].quotient = v; s->div[core].dirty = true; return;
    case 0x074: s->div[core].remainder = v; s->div[core].dirty = true; return;
    default:
        if (off >= 0x080 && off < 0x100) {
            int n = (int)((off - 0x80) >> 6);
            interp_write(&s->interp[core][n], (off - 0x80) & 0x3f, v);
        } else if (off >= 0x100 && off < 0x180) {
            s->spinlock &= ~(1u << ((off - 0x100) >> 2));
        }
        return;
    }
    sys->gpio_dirty = true;
}
