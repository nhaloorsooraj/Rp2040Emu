/*
 * timer.c - 64-bit microsecond TIMER with four alarms (DS 4.6).
 * The counter advances once per microsecond tick from the watchdog tick
 * generator; alarms compare against the low 32 bits.
 */
#include "rp2040.h"
#include <string.h>

void timer_reset(rp2040_t *sys)
{
    memset(&sys->timer, 0, sizeof sys->timer);
    sys->timer.dbgpause = 0x7;
}

void timer_tick_us(rp2040_t *sys)
{
    timer_t_ *t = &sys->timer;
    if (t->pause) return;
    t->time++;
    if (t->armed) {
        uint32_t lo = (uint32_t)t->time;
        for (int i = 0; i < 4; i++) {
            if ((t->armed >> i & 1) && t->alarm[i] == lo) {
                t->armed &= ~(1u << i);
                t->intr |= 1u << i;
                sys->irq_dirty = true;
            }
        }
    }
}

/* Microseconds until the next armed alarm fires, or -1 */
int64_t timer_us_to_next_alarm(rp2040_t *sys)
{
    timer_t_ *t = &sys->timer;
    int64_t best = -1;
    for (int i = 0; i < 4; i++) {
        if (!(t->armed >> i & 1)) continue;
        uint32_t d = t->alarm[i] - (uint32_t)t->time;
        if (d == 0) d = 0xffffffffu;   /* hit on the next wrap only */
        if (best < 0 || (int64_t)d < best) best = d;
    }
    return best;
}

bool timer_irq(rp2040_t *sys, int n)
{
    timer_t_ *t = &sys->timer;
    return ((t->intr | t->intf) & t->inte) >> n & 1;
}

uint32_t timer_read(rp2040_t *sys, uint32_t off)
{
    timer_t_ *t = &sys->timer;
    switch (off) {
    case 0x08: return t->latched_hi;                       /* TIMEHR */
    case 0x0c: t->latched_hi = (uint32_t)(t->time >> 32);  /* TIMELR latches high word */
               return (uint32_t)t->time;
    case 0x10: case 0x14: case 0x18: case 0x1c: return t->alarm[(off - 0x10) >> 2];
    case 0x20: return t->armed;
    case 0x24: return (uint32_t)(t->time >> 32);           /* TIMERAWH */
    case 0x28: return (uint32_t)t->time;                   /* TIMERAWL */
    case 0x2c: return t->dbgpause;
    case 0x30: return t->pause;
    case 0x34: return t->intr;
    case 0x38: return t->inte;
    case 0x3c: return t->intf;
    case 0x40: return (t->intr | t->intf) & t->inte;
    default:   return 0;
    }
}

void timer_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    timer_t_ *t = &sys->timer;
    sys->irq_dirty = true;
    switch (off) {
    case 0x00: t->time = (t->time & 0xffffffffu) | ((uint64_t)v << 32); break;  /* TIMEHW */
    case 0x04: t->time = (t->time & ~0xffffffffull) | v; break;                 /* TIMELW */
    case 0x10: case 0x14: case 0x18: case 0x1c: {
        int i = (int)(off - 0x10) >> 2;
        t->alarm[i] = v;
        t->armed |= 1u << i;
        break;
    }
    case 0x20: t->armed &= ~(v & 0xf); break;
    case 0x2c: t->dbgpause = v & 6; break;
    case 0x30: t->pause = v & 1; break;
    case 0x34: t->intr &= ~(v & 0xf); break;
    case 0x38: t->inte = v & 0xf; break;
    case 0x3c: t->intf = v & 0xf; break;
    default: break;
    }
}
