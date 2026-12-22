/*
 * adc.c - 12-bit SAR ADC with 5-input mux, temperature sensor, 4-entry
 * result FIFO, round-robin sampling and DMA/IRQ (DS 4.9).
 *
 * A conversion takes 96 clk_adc cycles (2 us at 48 MHz).  The sample is
 * taken from the input selected when the conversion starts.  AIN0..3 read
 * the voltage set on GPIO26..29 (--adc), or the digital pad level times
 * VREF if none was set.  AIN4 is the on-die sensor: V = 0.706 - (T-27) *
 * 0.001721 V, only when CS.TS_EN is set.  The converter is ideal (no noise,
 * no INL/DNL, no ENOB loss).
 */
#include "rp2040.h"
#include <string.h>

#define CS_EN         (1u << 0)
#define CS_TS_EN      (1u << 1)
#define CS_START_ONCE (1u << 2)
#define CS_START_MANY (1u << 3)
#define CS_READY      (1u << 8)
#define CS_ERR_STICKY (1u << 10)

#define FCS_EN      (1u << 0)
#define FCS_SHIFT   (1u << 1)
#define FCS_ERR     (1u << 2)
#define FCS_DREQ_EN (1u << 3)
#define FCS_UNDER   (1u << 10)
#define FCS_OVER    (1u << 11)

void adc_reset(rp2040_t *sys)
{
    adc_t *a = &sys->adc;
    double v[4], t = a->temp_c, ref = a->vref;
    memcpy(v, a->volts, sizeof v);                 /* the analogue world survives */
    memset(a, 0, sizeof *a);
    memcpy(a->volts, v, sizeof v);
    a->temp_c = t;
    a->vref = ref;
    sys->irq_dirty = true;
}

static uint64_t cycle_ps(rp2040_t *sys)
{
    return sys->adc_hz ? 1000000000000ull / sys->adc_hz : 0;
}

static uint32_t sample(rp2040_t *sys, uint32_t ain)
{
    adc_t *a = &sys->adc;
    double vref = a->vref > 0 ? a->vref : 3.3, v;
    if (ain < 4) {
        v = a->volts[ain];
        if (v < 0) v = ((sys->gpio.level >> (26 + ain)) & 1) ? vref : 0.0;
    } else if (ain == 4) {
        if (!(a->cs & CS_TS_EN)) return 0;
        v = 0.706 - (a->temp_c - 27.0) * 0.001721;
    } else return 0;                               /* AINSEL 5..7: no input */
    double code = v / vref * 4096.0;
    if (code < 0) code = 0;
    if (code > 4095) code = 4095;
    return (uint32_t)code;
}

static void start(rp2040_t *sys, uint64_t at)
{
    adc_t *a = &sys->adc;
    uint64_t cp = cycle_ps(sys);
    if (!cp || !(a->cs & CS_EN) || a->busy) return;
    a->busy = true;
    a->done_ps = at + 96 * cp;
    uint32_t d = a->div >> 8, f = a->div & 0xff;
    if (a->div) a->next_start_ps = at + (uint64_t)((1.0 + d + f / 256.0) * (double)cp);
    else a->next_start_ps = a->done_ps;
    if (a->next_start_ps < a->done_ps) a->next_start_ps = a->done_ps;
}

static void finish(rp2040_t *sys)
{
    adc_t *a = &sys->adc;
    uint32_t ain = (a->cs >> 12) & 7;
    a->busy = false;
    a->result = sample(sys, ain);
    if (a->fcs & FCS_EN) {
        uint16_t e = (uint16_t)((a->fcs & FCS_SHIFT) ? a->result >> 4 : a->result);
        if (a->f_cnt < 4) { a->fifo[(a->f_rd + a->f_cnt) & 3] = e; a->f_cnt++; }
        else a->fcs |= FCS_OVER;
    }
    uint32_t rr = (a->cs >> 16) & 0x1f;              /* round robin: next enabled input */
    if (rr) {
        for (uint32_t k = 1; k <= 5; k++) {
            uint32_t n = (ain + k) % 5;
            if (rr >> n & 1) { a->cs = (a->cs & ~(7u << 12)) | (n << 12); break; }
        }
    }
    sys->irq_dirty = true;
}

void adc_step(rp2040_t *sys)
{
    adc_t *a = &sys->adc;
    uint64_t now = sys->time_ps;
    if (a->busy && now >= a->done_ps) finish(sys);
    if (!a->busy && (a->cs & CS_START_MANY) && now >= a->next_start_ps) start(sys, now);
}

bool adc_idle(rp2040_t *sys)
{
    return !sys->adc.busy && !(sys->adc.cs & CS_START_MANY);
}

static uint32_t thresh(const adc_t *a) { return (a->fcs >> 24) & 0xf; }

bool adc_irq(rp2040_t *sys)
{
    adc_t *a = &sys->adc;
    uint32_t intr = a->f_cnt >= thresh(a);
    return ((intr | a->intf) & a->inte & 1) != 0;
}

bool adc_dreq(rp2040_t *sys)
{
    adc_t *a = &sys->adc;
    return (a->fcs & FCS_DREQ_EN) && a->f_cnt && a->f_cnt >= thresh(a);
}

uint32_t adc_read(rp2040_t *sys, uint32_t off)
{
    adc_t *a = &sys->adc;
    switch (off) {
    case 0x00: return (a->cs & ~(CS_READY | CS_START_ONCE)) | (((a->cs & CS_EN) && !a->busy) ? CS_READY : 0);
    case 0x04: return a->result;
    case 0x08: return (a->fcs & 0x0f000c0fu) | ((uint32_t)a->f_cnt << 16) |
                      (a->f_cnt == 0 ? 1u << 8 : 0) | (a->f_cnt == 4 ? 1u << 9 : 0);
    case 0x0c: {
        if (!a->f_cnt) { a->fcs |= FCS_UNDER; return 0; }
        uint16_t v = a->fifo[a->f_rd];
        a->f_rd = (a->f_rd + 1) & 3; a->f_cnt--;
        sys->irq_dirty = true;
        return v;
    }
    case 0x10: return a->div;
    case 0x14: return a->f_cnt >= thresh(a);
    case 0x18: return a->inte;
    case 0x1c: return a->intf;
    case 0x20: return ((a->f_cnt >= thresh(a)) | a->intf) & a->inte & 1;
    default: return 0;
    }
}

void adc_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    adc_t *a = &sys->adc;
    switch (off) {
    case 0x00: {
        uint32_t keep = a->cs & CS_ERR_STICKY & ~v;
        a->cs = (v & 0x001f700fu) | keep;
        if (!(a->cs & CS_EN)) a->busy = false;
        if (v & CS_START_ONCE) start(sys, sys->time_ps);
        if ((v & CS_START_MANY) && !a->busy) { a->next_start_ps = sys->time_ps; }
        break;
    }
    case 0x08:
        a->fcs = (a->fcs & ~0x0f00000fu & ~(v & (FCS_UNDER | FCS_OVER))) | (v & 0x0f00000fu);
        break;
    case 0x10: a->div = v & 0xffffff; break;
    case 0x18: a->inte = v & 1; break;
    case 0x1c: a->intf = v & 1; break;
    default: break;
    }
    sys->irq_dirty = true;
}
