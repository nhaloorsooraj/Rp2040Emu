/*
 * pwm.c - 8 PWM slices, 16 outputs (DS 4.5).
 * Free-running and phase-correct counting, 8.4 fractional divider, output
 * inversion, the wrap interrupt, double-buffered CC/TOP (latched on wrap, or
 * immediately while the slice is disabled), PH_ADV/PH_RET, and the B-pin
 * input modes: level-gated divider, rising-edge and falling-edge counting
 * (edges still pass through the fractional divider).
 */
#include "rp2040.h"
#include <string.h>

#define CSR_EN      (1u << 0)
#define CSR_PH_CORRECT (1u << 1)
#define CSR_A_INV   (1u << 2)
#define CSR_B_INV   (1u << 3)
#define CSR_DIVMODE(c) (((c) >> 4) & 3)

void pwm_reset(rp2040_t *sys)
{
    memset(&sys->pwm, 0, sizeof sys->pwm);
    for (int i = 0; i < 8; i++) { sys->pwm.s[i].div = 0x10; sys->pwm.s[i].top = sys->pwm.s[i].top_l = 0xffff; }
    sys->pwm_running = false;
}

static void update_outputs(rp2040_t *sys, int i)
{
    pwm_slice_t *s = &sys->pwm.s[i];
    uint32_t a = s->ctr < (s->cc_l & 0xffff);
    uint32_t b = s->ctr < (s->cc_l >> 16);
    if (s->csr & CSR_A_INV) a ^= 1;
    if (s->csr & CSR_B_INV) b ^= 1;
    uint8_t old = sys->pwm.out;
    sys->pwm.out = (uint8_t)((sys->pwm.out & ~(3u << (2 * i))) | (a << (2 * i)) | (b << (2 * i + 1)));
    if (old != sys->pwm.out) sys->gpio_dirty = true;
}

static uint8_t b_input(rp2040_t *sys, int i)
{
    for (int p = 2 * i + 1; p < NUM_GPIO; p += 16)
        if ((sys->gpio.ctrl[p] & 0x1f) == 4) return (uint8_t)((sys->gpio.in >> p) & 1);
    return 0;
}

void pwm_step(rp2040_t *sys)
{
    pwm_t *p = &sys->pwm;
    for (int i = 0; i < 8; i++) {
        pwm_slice_t *s = &p->s[i];
        if (!(s->csr & CSR_EN)) continue;
        uint32_t mode = CSR_DIVMODE(s->csr);
        if (mode) {                                /* B pin is an input */
            uint8_t bl = b_input(sys, i);
            bool go = mode == 1 ? bl : mode == 2 ? (bl && !s->b_prev) : (!bl && s->b_prev);
            s->b_prev = bl;
            if (!go) continue;
        }
        uint32_t div = s->div & 0xfff;             /* 8.4 */
        if ((div >> 4) == 0) div = (256u << 4) | (div & 15);
        s->frac_acc += 16;
        if (s->frac_acc < div) continue;
        s->frac_acc -= div;
        if (s->ph_ret) { s->ph_ret = 0; continue; }
        uint32_t top = s->top_l & 0xffff;
        bool wrap = false;
        if (s->csr & CSR_PH_CORRECT) {
            if (!s->count_down) { if (s->ctr >= top) { s->count_down = true; if (s->ctr) s->ctr--; } else s->ctr++; }
            else if (s->ctr == 0) { s->count_down = false; s->ctr++; wrap = true; }
            else s->ctr--;
        } else {
            if (s->ctr >= top) { s->ctr = 0; wrap = true; } else s->ctr++;
        }
        if (wrap) { p->intr |= 1u << i; sys->irq_dirty = true; dma_pwm_wrap(sys, i); s->cc_l = s->cc; s->top_l = s->top; }
        update_outputs(sys, i);
    }
}

static void refresh_running(rp2040_t *sys)
{
    sys->pwm_running = false;
    for (int i = 0; i < 8; i++) if (sys->pwm.s[i].csr & CSR_EN) sys->pwm_running = true;
}

bool pwm_irq(rp2040_t *sys)
{
    return ((sys->pwm.intr | sys->pwm.intf) & sys->pwm.inte) != 0;
}

uint32_t pwm_read(rp2040_t *sys, uint32_t off)
{
    pwm_t *p = &sys->pwm;
    if (off < 0xa0) {
        pwm_slice_t *s = &p->s[off / 0x14];
        switch (off % 0x14) {
        case 0x00: return s->csr;
        case 0x04: return s->div;
        case 0x08: return s->ctr;
        case 0x0c: return s->cc;
        default:   return s->top;
        }
    }
    switch (off) {
    case 0xa0: { uint32_t v = 0; for (int i = 0; i < 8; i++) v |= (p->s[i].csr & 1) << i; return v; }
    case 0xa4: return p->intr;
    case 0xa8: return p->inte;
    case 0xac: return p->intf;
    case 0xb0: return (p->intr | p->intf) & p->inte;
    default: return 0;
    }
}

void pwm_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    pwm_t *p = &sys->pwm;
    sys->irq_dirty = true;
    if (off < 0xa0) {
        int i = (int)(off / 0x14);
        pwm_slice_t *s = &p->s[i];
        switch (off % 0x14) {
        case 0x00:
            s->csr = v & 0x3f;                     /* PH_RET / PH_ADV self-clear */
            if ((v & (1u << 6)) && (s->csr & CSR_EN)) s->ph_ret = 1;
            if ((v & (1u << 7)) && (s->csr & CSR_EN)) {
                uint32_t top = s->top_l & 0xffff;
                if (s->ctr >= top) { s->ctr = 0; p->intr |= 1u << i; s->cc_l = s->cc; s->top_l = s->top; }
                else s->ctr++;
            }
            break;
        case 0x04: s->div = v & 0xfff; break;
        case 0x08: s->ctr = v & 0xffff; break;
        case 0x0c: s->cc = v; break;
        default:   s->top = v & 0xffff; break;
        }
        if (!(s->csr & CSR_EN)) { s->cc_l = s->cc; s->top_l = s->top; }   /* not running: no buffering */
        update_outputs(sys, i);
        refresh_running(sys);
        return;
    }
    switch (off) {
    case 0xa0: for (int i = 0; i < 8; i++) {
                   p->s[i].csr = (p->s[i].csr & ~1u) | ((v >> i) & 1);
                   if (!(v >> i & 1)) { p->s[i].cc_l = p->s[i].cc; p->s[i].top_l = p->s[i].top; }
               }
               refresh_running(sys); break;
    case 0xa4: p->intr &= ~v; break;
    case 0xa8: p->inte = v & 0xff; break;
    case 0xac: p->intf = v & 0xff; break;
    default: break;
    }
}
