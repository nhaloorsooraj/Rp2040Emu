/*
 * rtc.c - Real-time clock (DS 4.8).
 *
 * Counts whole seconds from clk_rtc / (CLKDIV_M1 + 1).  Calendar rules are
 * the chip's own: a year divisible by 4 is a leap year unless
 * CTRL.FORCE_NOTLEAPYEAR is set (no century rule).  The alarm compares the
 * enabled fields on every 1 Hz tick; the interrupt is raised on the tick
 * where they start to match and held until MATCH_ENA is cleared (which is
 * how the SDK acknowledges it), so a re-armed repeating alarm does not fire
 * again within the same second.
 * Reading RTC_0 latches RTC_1 so the two halves are coherent.
 */
#include "rp2040.h"
#include <string.h>

#define CTRL_ENABLE (1u << 0)
#define CTRL_ACTIVE (1u << 1)
#define CTRL_LOAD   (1u << 4)
#define CTRL_NOLEAP (1u << 8)

void rtc_reset(rp2040_t *sys)
{
    memset(&sys->rtc, 0, sizeof sys->rtc);
    sys->rtc.next_ps = UINT64_MAX;
    sys->irq_dirty = true;
}

static uint64_t sec_ps(rp2040_t *sys)
{
    if (!sys->rtc_hz) return 0;
    return (uint64_t)(sys->rtc.clkdiv_m1 + 1) * 1000000000000ull / sys->rtc_hz;
}

static uint32_t days_in_month(rtc_t *r)
{
    static const uint8_t d[13] = { 31, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    if (r->month == 2 && !(r->year & 3) && !(r->ctrl & CTRL_NOLEAP)) return 29;
    return d[r->month <= 12 ? r->month : 0];
}

static bool match(rtc_t *r)
{
    uint32_t a = r->irq0, b = r->irq1;
    if (!(a & (1u << 28))) return false;
    if ((a & (1u << 26)) && ((a >> 12) & 0xfff) != r->year)  return false;
    if ((a & (1u << 25)) && ((a >> 8) & 0xf)    != r->month) return false;
    if ((a & (1u << 24)) && (a & 0x1f)          != r->day)   return false;
    if ((b & (1u << 31)) && ((b >> 24) & 7)     != r->dotw)  return false;
    if ((b & (1u << 30)) && ((b >> 16) & 0x1f)  != r->hour)  return false;
    if ((b & (1u << 29)) && ((b >> 8) & 0x3f)   != r->min)   return false;
    if ((b & (1u << 28)) && (b & 0x3f)          != r->sec)   return false;
    return true;
}

static void tick(rp2040_t *sys)
{
    rtc_t *r = &sys->rtc;
    bool before = match(r);
    if (++r->sec >= 60) {
        r->sec = 0;
        if (++r->min >= 60) {
            r->min = 0;
            if (++r->hour >= 24) {
                r->hour = 0;
                r->dotw = (r->dotw + 1) % 7;
                if (++r->day > days_in_month(r)) {
                    r->day = 1;
                    if (++r->month > 12) { r->month = 1; r->year = (r->year + 1) & 0xfff; }
                }
            }
        }
    }
    if (match(r) && !before) { r->alarm = true; sys->irq_dirty = true; }   /* fires on the tick that matches */
}

void rtc_step(rp2040_t *sys)
{
    rtc_t *r = &sys->rtc;
    if (!(r->ctrl & CTRL_ENABLE)) return;
    uint64_t sp = sec_ps(sys);
    if (!sp) return;
    if (r->next_ps == UINT64_MAX) r->next_ps = sys->time_ps + sp;   /* clock just arrived */
    while (sys->time_ps >= r->next_ps) { tick(sys); r->next_ps += sp; }
}

/* The RTC catches up on its own after a fast-forward; only an armed alarm
   whose interrupt is enabled needs the jump to stop at the next second. */
uint64_t rtc_next_event_ps(rp2040_t *sys)
{
    rtc_t *r = &sys->rtc;
    if (!(r->ctrl & CTRL_ENABLE) || !(r->irq0 & (1u << 28)) || !(r->inte & 1)) return UINT64_MAX;
    return r->next_ps;
}

bool rtc_idle(rp2040_t *sys) { (void)sys; return true; }

bool rtc_irq(rp2040_t *sys)
{
    rtc_t *r = &sys->rtc;
    return (((uint32_t)r->alarm | r->intf) & r->inte & 1) != 0;
}

uint32_t rtc_read(rp2040_t *sys, uint32_t off)
{
    rtc_t *r = &sys->rtc;
    rtc_step(sys);
    switch (off) {
    case 0x00: return r->clkdiv_m1;
    case 0x04: return r->setup0;
    case 0x08: return r->setup1;
    case 0x0c: return r->ctrl | ((r->ctrl & CTRL_ENABLE) ? CTRL_ACTIVE : 0);
    case 0x10: return r->irq0 | ((r->irq0 & (1u << 28)) ? 1u << 29 : 0);   /* MATCH_ACTIVE = synced MATCH_ENA */
    case 0x14: return r->irq1;
    case 0x18: return r->rtc1_latch;
    case 0x1c:
        r->rtc1_latch = (r->year << 12) | (r->month << 8) | r->day;
        return (r->dotw << 24) | (r->hour << 16) | (r->min << 8) | r->sec;
    case 0x20: return r->alarm;
    case 0x24: return r->inte;
    case 0x28: return r->intf;
    case 0x2c: return ((uint32_t)r->alarm | r->intf) & r->inte & 1;
    default: return 0;
    }
}

void rtc_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    rtc_t *r = &sys->rtc;
    rtc_step(sys);
    switch (off) {
    case 0x00: r->clkdiv_m1 = v & 0xffff; break;
    case 0x04: r->setup0 = v & 0x00ffff1f; break;
    case 0x08: r->setup1 = v & 0x071f3f3f; break;
    case 0x0c: {
        bool was = r->ctrl & CTRL_ENABLE;
        r->ctrl = v & (CTRL_ENABLE | CTRL_NOLEAP);
        if (v & CTRL_LOAD) {
            r->year = (r->setup0 >> 12) & 0xfff; r->month = (r->setup0 >> 8) & 0xf; r->day = r->setup0 & 0x1f;
            r->dotw = (r->setup1 >> 24) & 7; r->hour = (r->setup1 >> 16) & 0x1f;
            r->min = (r->setup1 >> 8) & 0x3f; r->sec = r->setup1 & 0x3f;
            r->rtc1_latch = (r->year << 12) | (r->month << 8) | r->day;
        }
        if (!was && (r->ctrl & CTRL_ENABLE)) {
            uint64_t sp = sec_ps(sys);
            r->next_ps = sp ? sys->time_ps + sp : UINT64_MAX;
        }
        break;
    }
    case 0x10: r->irq0 = v & 0x17ffff1f; if (!(v & (1u << 28))) r->alarm = false; break;
    case 0x14: r->irq1 = v & 0xf71f3f3f; break;
    case 0x24: r->inte = v & 1; break;
    case 0x28: r->intf = v & 1; break;
    default: break;
    }
    sys->irq_dirty = true;
}
