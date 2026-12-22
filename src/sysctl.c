/*
 * sysctl.c - Chip-level control blocks:
 *   RESETS (DS 2.14), CLOCKS (2.15), XOSC (2.16), ROSC (2.17), PLL_SYS /
 *   PLL_USB (2.18), WATCHDOG (4.7), PSM (2.13), VREG_AND_CHIP_RESET (2.10),
 *   SYSCFG (2.21).
 * Oscillators start instantly and PLLs lock instantly; the derived clk_sys
 * frequency is used to convert CPU cycles into real time.
 */
#include "rp2040.h"
#include <stdlib.h>
#include <string.h>

#define XOSC_HZ 12000000u
#define ROSC_HZ 6500000u

enum { CLK_GPOUT0, CLK_GPOUT1, CLK_GPOUT2, CLK_GPOUT3, CLK_REF, CLK_SYS, CLK_PERI, CLK_USB, CLK_ADC, CLK_RTC };

void sysctl_reset(rp2040_t *sys, bool power_on)
{
    sysctl_t *s = &sys->ctl;
    uint32_t scratch[8], reason = s->wd_reason;
    memcpy(scratch, s->wd_scratch, sizeof scratch);
    memset(s, 0, sizeof *s);
    if (!power_on) { memcpy(s->wd_scratch, scratch, sizeof scratch); s->wd_reason = reason; }
    s->reset = 0x01ffffffu;
    for (int i = 0; i < 10; i++) s->clk[i][1] = 0x100;        /* DIV = 1.0 */
    for (int i = 0; i < 2; i++) { s->pll[i][0] = 1; s->pll[i][1] = 0x2d; s->pll[i][3] = 0x77000; }
    s->xosc_ctrl = 0; s->xosc_startup = 0xc4;
    s->wd_tick = 0x200;
    s->vreg[0] = 0xb1; s->vreg[1] = 0x91;
    s->xip_ctrl = 0x3;
    s->rosc[0] = 0xfab000 | 0xaa0;
    s->rosc[4] = 0;
}

/* ---------------- clock tree ------------------------------------------- */
static uint32_t pll_hz(const sysctl_t *s, int i)
{
    uint32_t cs = s->pll[i][0], pwr = s->pll[i][1], fb = s->pll[i][2] & 0xfff, prim = s->pll[i][3];
    if (pwr & 1) return 0;                                     /* PD */
    uint32_t refdiv = cs & 0x3f, pd1 = (prim >> 16) & 7, pd2 = (prim >> 12) & 7;
    if (!refdiv || !fb || !pd1 || !pd2) return 0;
    return (uint32_t)((uint64_t)XOSC_HZ / refdiv * fb / (pd1 * pd2));
}

static uint32_t ref_hz(const sysctl_t *s)
{
    uint32_t ctrl = s->clk[CLK_REF][0], div = (s->clk[CLK_REF][1] >> 8) & 3;
    uint32_t src;
    switch (ctrl & 3) {
    case 0: src = ROSC_HZ; break;
    case 1: src = ((ctrl >> 5) & 3) == 0 ? pll_hz(s, 1) : 0; break;
    default: src = XOSC_HZ; break;
    }
    return div ? src / div : src;
}

static uint32_t gen_hz(const sysctl_t *s, int n, uint32_t sys_hz)
{
    uint32_t ctrl = s->clk[n][0];
    if (!(ctrl & (1u << 11))) return 0;                       /* ENABLE */
    uint32_t sel = (ctrl >> 5) & 7, src;
    if (n == CLK_PERI) {
        static const int map[] = { -1, 0, 1, 2, 3 };          /* sys, pll_sys, pll_usb, rosc, xosc */
        int m = sel < 5 ? map[sel] : -2;
        src = m == -1 ? sys_hz : m == 0 ? pll_hz(s, 0) : m == 1 ? pll_hz(s, 1) : m == 2 ? ROSC_HZ : m == 3 ? XOSC_HZ : 0;
        return src;                                           /* clk_peri has no divider */
    }
    switch (sel) {                                            /* usb / adc / rtc */
    case 0: src = pll_hz(s, 1); break;
    case 1: src = pll_hz(s, 0); break;
    case 2: src = ROSC_HZ; break;
    case 3: src = XOSC_HZ; break;
    default: src = 0; break;
    }
    uint32_t div = s->clk[n][1];
    if (n == CLK_RTC) { if (!div) div = 1u << 24; return (uint32_t)((uint64_t)src * 256 / div); }
    div = (div >> 8) & 3; if (!div) div = 4;
    return src / div;
}

static void update_tick(rp2040_t *sys)
{
    sysctl_t *s = &sys->ctl;
    uint32_t cyc = s->wd_tick & 0x1ff;
    uint64_t old = sys->tick_ps;
    if (!(s->wd_tick & (1u << 9)) || !cyc || !sys->ref_hz) sys->tick_ps = 0;
    else sys->tick_ps = (uint64_t)cyc * 1000000000000ull / sys->ref_hz;
    if (sys->tick_ps != old) sys->next_tick_ps = sys->tick_ps ? sys->time_ps + sys->tick_ps : UINT64_MAX;
}

void rp2040_update_clocks(rp2040_t *sys)
{
    sysctl_t *s = &sys->ctl;
    uint32_t ctrl = s->clk[CLK_SYS][0], div = s->clk[CLK_SYS][1];
    uint64_t src;
    if (!(ctrl & 1)) src = ref_hz(s);
    else switch ((ctrl >> 5) & 7) {
        case 0: src = pll_hz(s, 0); break;
        case 1: src = pll_hz(s, 1); break;
        case 2: src = ROSC_HZ; break;
        case 3: src = XOSC_HZ; break;
        default: src = 0; break;
    }
    if (div < 256) div = 256;                                 /* INT=0 treated as 1 */
    uint64_t hz = src * 256 / div;
    if (hz < 1000000) hz = hz ? hz : ROSC_HZ;
    sys->sys_hz = (uint32_t)hz;
    sys->ps_per_cycle = (uint32_t)(1000000000000ull / hz);
    sys->ref_hz  = ref_hz(s);
    sys->peri_hz = gen_hz(s, CLK_PERI, sys->sys_hz);
    sys->usb_hz  = gen_hz(s, CLK_USB, sys->sys_hz);
    sys->adc_hz  = gen_hz(s, CLK_ADC, sys->sys_hz);
    sys->rtc_hz  = gen_hz(s, CLK_RTC, sys->sys_hz);
    update_tick(sys);
}

static uint32_t fc0_measure(rp2040_t *sys)
{
    sysctl_t *s = &sys->ctl;
    uint32_t src = s->clk_other[(0x94 - 0x78) / 4] & 0xff, hz = 0;
    switch (src) {
    case 0x01: hz = pll_hz(s, 0); break;
    case 0x02: hz = pll_hz(s, 1); break;
    case 0x03: hz = ROSC_HZ; break;
    case 0x05: hz = XOSC_HZ; break;
    case 0x08: hz = ref_hz(s); break;
    case 0x09: hz = sys->sys_hz; break;
    case 0x0a: hz = sys->sys_hz; break;                         /* clk_peri ~ clk_sys */
    case 0x0b: case 0x0c: hz = 48000000u; break;               /* clk_usb / clk_adc */
    case 0x0d: hz = 46875u; break;                              /* clk_rtc */
    default: hz = 0; break;
    }
    return (hz / 1000) << 5;
}

/* ---------------- peripheral reset hook -------------------------------- */
static void apply_resets(rp2040_t *sys, uint32_t newly_reset)
{
    if (newly_reset & (1u << 0))  adc_reset(sys);
    if (newly_reset & (1u << 2))  dma_reset(sys);
    if (newly_reset & (1u << 3))  i2c_reset(sys, 0);
    if (newly_reset & (1u << 4))  i2c_reset(sys, 1);
    if (newly_reset & (1u << 15)) rtc_reset(sys);
    if (newly_reset & (1u << 16)) spi_reset(sys, 0);
    if (newly_reset & (1u << 17)) spi_reset(sys, 1);
    if (newly_reset & (1u << 24)) usb_reset(sys);
    if (newly_reset & ((1u << 5) | (1u << 8))) gpio_reset(sys);
    if (newly_reset & (1u << 10)) pio_reset(&sys->pio[0], 0);
    if (newly_reset & (1u << 11)) pio_reset(&sys->pio[1], 1);
    if (newly_reset & (1u << 14)) pwm_reset(sys);
    if (newly_reset & (1u << 21)) timer_reset(sys);
    if (newly_reset & (1u << 22)) uart_reset(sys, 0);
    if (newly_reset & (1u << 23)) uart_reset(sys, 1);
    sys->irq_dirty = true;
    sys->gpio_dirty = true;
}

/* ---------------- watchdog --------------------------------------------- */
void watchdog_tick_us(rp2040_t *sys)
{
    sysctl_t *s = &sys->ctl;
    if (!(s->wd_ctrl & (1u << 30))) return;
    s->wd_count -= 2;                    /* RP2040-E1: counter decrements twice per tick */
    if (s->wd_count <= 0) {
        s->wd_count = 0;
        s->wd_reason = 1;                /* TIMER */
        rp2040_stop(sys, -1, "watchdog timeout");
    }
}

/* ---------------- register interface ----------------------------------- */
uint32_t sysctl_read(rp2040_t *sys, int slot, uint32_t off)
{
    sysctl_t *s = &sys->ctl;
    switch (slot) {
    case APB_RESETS:
        if (off == 0x0) return s->reset;
        if (off == 0x4) return s->wdsel;
        if (off == 0x8) return ~s->reset & 0x01ffffffu;
        return 0;
    case APB_CLOCKS:
        if (off < 0x78) {
            int n = (int)off / 12, r = (int)(off % 12) / 4;
            if (r == 2) {                                        /* SELECTED */
                if (n == CLK_REF) return 1u << (s->clk[n][0] & 3);
                if (n == CLK_SYS) return 1u << (s->clk[n][0] & 1);
                return 1;
            }
            return s->clk[n][r];
        }
        if (off == 0x98) return 0x10;                            /* FC0_STATUS: DONE */
        if (off == 0x9c) return fc0_measure(sys);
        if (off == 0xb0) return 0xffffffffu;                     /* ENABLED0 */
        if (off == 0xb4) return 0x7fff;                          /* ENABLED1 */
        return s->clk_other[((off - 0x78) / 4) & 15];
    case APB_XOSC:
        switch (off) {
        case 0x00: return s->xosc_ctrl;
        case 0x04: return ((s->xosc_ctrl >> 12) & 0xfff) == 0xfab ? 0x80001000u : 0;  /* STABLE|ENABLED */
        case 0x08: return s->xosc_dormant;
        case 0x0c: return s->xosc_startup;
        default: return 0;
        }
    case APB_PLL_SYS: case APB_PLL_USB: {
        int i = slot == APB_PLL_USB;
        if (off == 0x0) return s->pll[i][0] | ((s->pll[i][1] & 1) ? 0 : 0x80000000u);   /* LOCK */
        if (off <= 0xc) return s->pll[i][off >> 2];
        return 0;
    }
    case APB_WATCHDOG:
        switch (off) {
        case 0x00: return (s->wd_ctrl & ~0xffffffu) | ((uint32_t)s->wd_count & 0xffffff);
        case 0x08: return s->wd_reason;
        case 0x2c: return s->wd_tick | ((s->wd_tick & (1u << 9)) ? (1u << 10) : 0);
        default:
            if (off >= 0x0c && off <= 0x28) return s->wd_scratch[(off - 0x0c) >> 2];
            return 0;
        }
    case APB_PSM:
        switch (off) {
        case 0x0: return s->psm_frce_on;
        case 0x4: return s->psm_frce_off;
        case 0x8: return s->psm_wdsel;
        case 0xc: return 0x1ffff & ~s->psm_frce_off;            /* DONE */
        default: return 0;
        }
    case APB_ROSC:
        if (off == 0x18) return 0x80001000u;                     /* STATUS: STABLE|ENABLED */
        if (off == 0x1c) return (uint32_t)rand() & 1;            /* RANDOMBIT */
        return off < 0x28 ? s->rosc[off >> 2] : 0;
    case APB_VREG:
        return off < 0xc ? s->vreg[off >> 2] : 0;
    case APB_SYSCFG:
        return off < 0x20 ? s->syscfg[off >> 2] : 0;
    default:
        return 0;
    }
}

void sysctl_write(rp2040_t *sys, int slot, uint32_t off, uint32_t v)
{
    sysctl_t *s = &sys->ctl;
    switch (slot) {
    case APB_RESETS:
        if (off == 0x0) {
            uint32_t nv = v & 0x01ffffffu;
            apply_resets(sys, nv & ~s->reset);
            s->reset = nv;
        } else if (off == 0x4) s->wdsel = v;
        return;
    case APB_CLOCKS:
        if (off < 0x78) {
            int n = (int)off / 12, r = (int)(off % 12) / 4;
            if (r < 2) s->clk[n][r] = v;
            rp2040_update_clocks(sys);
        } else s->clk_other[((off - 0x78) / 4) & 15] = v;
        return;
    case APB_XOSC:
        switch (off) {
        case 0x00: s->xosc_ctrl = v; break;
        case 0x08: s->xosc_dormant = v; break;
        case 0x0c: s->xosc_startup = v; break;
        default: break;
        }
        return;
    case APB_PLL_SYS: case APB_PLL_USB: {
        int i = slot == APB_PLL_USB;
        if (off <= 0xc) s->pll[i][off >> 2] = off == 0 ? (v & 0x13f) : v;
        rp2040_update_clocks(sys);
        return;
    }
    case APB_WATCHDOG:
        switch (off) {
        case 0x00:
            s->wd_ctrl = v & 0x47000000u;
            if (v & (1u << 31)) { s->wd_reason = 2; rp2040_stop(sys, -1, "watchdog force trigger"); }
            break;
        case 0x04: s->wd_count = v & 0xffffff; break;
        case 0x2c: s->wd_tick = v & 0x3ff; update_tick(sys); break;
        default:
            if (off >= 0x0c && off <= 0x28) s->wd_scratch[(off - 0x0c) >> 2] = v;
            break;
        }
        return;
    case APB_PSM:
        switch (off) {
        case 0x0: s->psm_frce_on = v & 0x1ffff; break;
        case 0x4: {
            uint32_t old = s->psm_frce_off;
            s->psm_frce_off = v & 0x1ffff;
            if ((v & (1u << 16)) && !(old & (1u << 16))) {      /* proc1 forced off */
                sys->core[1].state = CPU_OFF;
            } else if (!(v & (1u << 16)) && (old & (1u << 16))) { /* released: back to boot ROM */
                cpu_reset(&sys->core[1]);
                bootrom_boot_core(&sys->core[1]);
            }
            break;
        }
        case 0x8: s->psm_wdsel = v & 0x1ffff; break;
        default: break;
        }
        return;
    case APB_ROSC:
        if (off < 0x28) s->rosc[off >> 2] = v;
        return;
    case APB_VREG:
        if (off < 0xc) s->vreg[off >> 2] = v;
        return;
    case APB_SYSCFG:
        if (off < 0x20) { s->syscfg[off >> 2] = v; sys->irq_dirty = true; }
        return;
    default:
        return;
    }
}
