/*
 * gpio.c - User bank IO: IO_BANK0 function select / overrides / interrupts
 * and PADS_BANK0 pad controls (DS 2.19).  gpio_update() resolves, for every
 * pin, which peripheral drives it, the pad level and the input value seen by
 * all peripherals.
 */
#include "rp2040.h"
#include <string.h>

#define FUNC_SPI  1
#define FUNC_UART 2
#define FUNC_I2C  3
#define FUNC_PWM  4
#define FUNC_SIO  5
#define FUNC_PIO0 6
#define FUNC_PIO1 7
#define FUNC_NULL 0x1f

#define PAD_OD  (1u << 7)
#define PAD_IE  (1u << 6)
#define PAD_PUE (1u << 3)
#define PAD_PDE (1u << 2)

void gpio_reset(rp2040_t *sys)
{
    gpio_t *g = &sys->gpio;
    uint32_t ext_drive = g->ext_drive, ext_level = g->ext_level, gen = g->ctrl_gen;  /* the outside world survives a chip reset */
    memset(g, 0, sizeof *g);
    g->ext_drive = ext_drive; g->ext_level = ext_level;
    g->ctrl_gen = gen + 1;
    for (int i = 0; i < NUM_GPIO; i++) { g->ctrl[i] = FUNC_NULL; g->pads[i] = 0x56; }
    sys->gpio_dirty = true;
}

void gpio_drive(rp2040_t *sys, int pin, int level)
{
    gpio_t *g = &sys->gpio;
    if (pin < 0 || pin >= NUM_GPIO) return;
    if (level < 0) g->ext_drive &= ~(1u << pin);
    else {
        g->ext_drive |= 1u << pin;
        g->ext_level = (g->ext_level & ~(1u << pin)) | ((uint32_t)(level & 1) << pin);
    }
    sys->gpio_dirty = true;
}

static void periph_out(rp2040_t *sys, int pin, uint32_t func, uint32_t *out, uint32_t *oe)
{
    uint32_t bit = 1u << pin;
    switch (func) {
    case FUNC_SIO:  *out = (sys->sio.gpio_out & bit) != 0; *oe = (sys->sio.gpio_oe & bit) != 0; break;
    case FUNC_PIO0: *out = (sys->pio[0].pin_out & bit) != 0; *oe = (sys->pio[0].pin_oe & bit) != 0; break;
    case FUNC_PIO1: *out = (sys->pio[1].pin_out & bit) != 0; *oe = (sys->pio[1].pin_oe & bit) != 0; break;
    case FUNC_PWM:
        *out = (sys->pwm.out >> (pin & 15)) & 1;
        *oe = !(pin & 1) || !((sys->pwm.s[(pin & 15) >> 1].csr >> 4) & 3);   /* B is an input in DIVMODE 1-3 */
        break;
    case FUNC_UART: *out = uart_pin_out(sys, pin, oe); break;
    case FUNC_SPI:  *out = spi_pin_out(sys, pin, oe); break;
    case FUNC_I2C:  *out = 0; *oe = 0; break;      /* open drain, released between transfers */
    default: *out = 0; *oe = 0; break;
    }
}

void gpio_update(rp2040_t *sys)
{
    gpio_t *g = &sys->gpio;
    if (!sys->gpio_dirty) return;
    sys->gpio_dirty = false;

    uint32_t out = 0, oe = 0, level = 0, in = 0, pout = 0, poe = 0, pin_ = 0;
    for (int i = 0; i < NUM_GPIO; i++) {
        uint32_t ctrl = g->ctrl[i], pad = g->pads[i];
        uint32_t o, e;
        periph_out(sys, i, ctrl & 0x1f, &o, &e);
        pout |= o << i; poe |= e << i;
        switch ((ctrl >> 8) & 3) { case 1: o ^= 1; break; case 2: o = 0; break; case 3: o = 1; break; }
        switch ((ctrl >> 12) & 3) { case 1: e ^= 1; break; case 2: e = 0; break; case 3: e = 1; break; }
        if (pad & PAD_OD) e = 0;
        uint32_t lv;
        if (e) lv = o;
        else if (g->ext_drive >> i & 1) lv = (g->ext_level >> i) & 1;
        else if ((pad & PAD_PUE) && (pad & PAD_PDE)) lv = (g->prev_level >> i) & 1;   /* bus keeper */
        else lv = (pad & PAD_PUE) ? 1 : 0;
        uint32_t iv = (pad & PAD_IE) ? lv : 0;
        pin_ |= iv << i;
        switch ((ctrl >> 16) & 3) { case 1: iv ^= 1; break; case 2: iv = 0; break; case 3: iv = 1; break; }
        out |= o << i; oe |= e << i; level |= lv << i; in |= iv << i;
    }

    /* IRQOVER (normal / invert / force low / force high), then edge detection */
    uint32_t irq_in = 0;
    for (int i = 0; i < NUM_GPIO; i++) {
        uint32_t v = (in >> i) & 1;
        switch ((g->ctrl[i] >> 28) & 3) { case 1: v ^= 1; break; case 2: v = 0; break; case 3: v = 1; break; }
        irq_in |= v << i;
    }
    uint32_t rose = irq_in & ~g->irq_in, fell = ~irq_in & g->irq_in;
    for (int i = 0; i < NUM_GPIO; i++) {
        if (!((rose | fell) >> i & 1)) continue;
        uint32_t sh = 4 * (uint32_t)(i & 7);
        if (rose >> i & 1) g->intr[i >> 3] |= 8u << sh;     /* EDGE_HIGH */
        else               g->intr[i >> 3] |= 4u << sh;     /* EDGE_LOW  */
        sys->irq_dirty = true;
    }
    if (in != g->in || irq_in != g->irq_in) sys->irq_dirty = true;
    g->irq_in = irq_in;

    g->out = out; g->oe = oe; g->in = in;
    g->peri_out = pout; g->peri_oe = poe; g->pad_in = pin_;
    g->prev_level = level;
    if (sys->vcd && level != g->level) {
        uint64_t ps = (uint64_t)(rp2040_time_us(sys) * 1e6);
        vcd_sample(sys->vcd, ps, level);
    }
    g->level = level;
}

/* raw interrupt status register `r` (pins 8r .. 8r+7) incl. level bits */
static uint32_t intr_raw(gpio_t *g, int r)
{
    uint32_t v = g->intr[r];
    for (int k = 0; k < 8; k++) {
        int pin = r * 8 + k;
        if (pin >= NUM_GPIO) break;
        uint32_t lv = (g->irq_in >> pin) & 1;
        v |= (lv ? 2u : 1u) << (4 * k);
    }
    return v;
}

bool gpio_irq(rp2040_t *sys, int core)
{
    gpio_t *g = &sys->gpio;
    for (int r = 0; r < 4; r++)
        if ((intr_raw(g, r) | g->intf[core][r]) & g->inte[core][r]) return true;
    return false;
}

uint32_t gpio_bank_read(rp2040_t *sys, uint32_t off)
{
    gpio_t *g = &sys->gpio;
    gpio_update(sys);
    if (off < 0xf0) {
        int pin = (int)(off >> 3);
        if (off & 4) return g->ctrl[pin];
        uint32_t b = 1u << pin, v = 0;              /* GPIOn_STATUS */
        if (g->peri_out & b) v |= 1u << 8;          /* OUTFROMPERI */
        if (g->out & b)      v |= 1u << 9;          /* OUTTOPAD    */
        if (g->peri_oe & b)  v |= 1u << 12;         /* OEFROMPERI  */
        if (g->oe & b)       v |= 1u << 13;         /* OETOPAD     */
        if (g->pad_in & b)   v |= 1u << 17;         /* INFROMPAD   */
        if (g->in & b)       v |= 1u << 19;         /* INTOPERI    */
        if (g->pad_in & b)   v |= 1u << 24;         /* IRQFROMPAD  */
        if (g->irq_in & b)   v |= 1u << 26;         /* IRQTOPROC   */
        return v;
    }
    if (off < 0x100) return intr_raw(g, (int)(off - 0xf0) >> 2);
    for (int core = 0; core < 2; core++) {
        uint32_t base = 0x100 + 0x30u * (uint32_t)core;
        if (off >= base && off < base + 0x30) {
            int r = (int)((off - base) & 0xf) >> 2;
            switch ((off - base) >> 4) {
            case 0: return g->inte[core][r];
            case 1: return g->intf[core][r];
            default: return (intr_raw(g, r) | g->intf[core][r]) & g->inte[core][r];
            }
        }
    }
    return 0;
}

void gpio_bank_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    gpio_t *g = &sys->gpio;
    sys->gpio_dirty = true;
    sys->irq_dirty = true;
    if (off < 0xf0) {
        if (off & 4) { g->ctrl[off >> 3] = v & 0x3003331fu; g->ctrl_gen++; }
        return;
    }
    if (off < 0x100) { g->intr[(off - 0xf0) >> 2] &= ~(v & 0xcccccccc); return; }  /* W1C edges */
    for (int core = 0; core < 2; core++) {
        uint32_t base = 0x100 + 0x30u * (uint32_t)core;
        if (off >= base && off < base + 0x30) {
            int r = (int)((off - base) & 0xf) >> 2;
            switch ((off - base) >> 4) {
            case 0: g->inte[core][r] = v; break;
            case 1: g->intf[core][r] = v; break;
            default: break;
            }
        }
    }
}

uint32_t pads_read(rp2040_t *sys, uint32_t off)
{
    if (off == 0) return sys->gpio.pads_voltage;
    if (off >= 4 && off < 4 + 4 * NUM_GPIO) return sys->gpio.pads[(off - 4) >> 2];
    if (off == 0x7c) return 0xda;                         /* SWCLK */
    if (off == 0x80) return 0x5a;                         /* SWD */
    return 0;
}

void pads_write(rp2040_t *sys, uint32_t off, uint32_t v)
{
    if (off == 0) sys->gpio.pads_voltage = v & 1;
    else if (off >= 4 && off < 4 + 4 * NUM_GPIO) sys->gpio.pads[(off - 4) >> 2] = v & 0xff;
    sys->gpio_dirty = true;
}
