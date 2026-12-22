/* rp2040emu_api.c - thin embedding API over the emulator core. */
#include "rp2040emu_api.h"
#include "../src/rp2040.h"
#include <stdio.h>
#include <string.h>

static char err[256];

const char *emu_error(void) { return err; }

emu_t *emu_open(const char *firmware)
{
    rp2040_t *sys = rp2040_create(FLASH_DEFAULT_SIZE);
    if (!sys) { snprintf(err, sizeof err, "out of memory"); return NULL; }
    sys->uart[0].out = sys->uart[1].out = NULL;    /* console goes to the ring buffer only */
    sys->allow_reboot = true;
    if (firmware && *firmware) {
        load_info_t info;
        if (!load_file(sys, firmware, &info)) {
            snprintf(err, sizeof err, "cannot load %s", firmware);
            rp2040_destroy(sys);
            return NULL;
        }
    }
    rp2040_reset(sys, true);
    err[0] = 0;
    return sys;
}

void emu_close(emu_t *e) { if (e) rp2040_destroy(e); }
void emu_reset(emu_t *e) { rp2040_reset(e, true); }
double emu_time_us(emu_t *e) { return rp2040_time_us(e); }

void emu_run_us(emu_t *e, double us)
{
    double target = rp2040_time_us(e) + us;
    /* the clock can change while running (boot runs from the ring oscillator) */
    while (!e->stop && rp2040_time_us(e) < target) {
        uint64_t c = (uint64_t)((target - rp2040_time_us(e)) * (e->sys_hz / 1e6)) + 1;
        if (c > 1000000) c = 1000000;
        rp2040_run(e, c);
    }
}

uint32_t emu_gpio_out(emu_t *e)   { return e->gpio.out; }
uint32_t emu_gpio_oe(emu_t *e)    { return e->gpio.oe; }
uint32_t emu_gpio_level(emu_t *e) { return e->gpio.level; }
void emu_gpio_drive(emu_t *e, int pin, int level) { gpio_drive(e, pin, level); }

uint32_t emu_gpio_pulls(emu_t *e, int up)
{
    uint32_t m = 0;
    for (int i = 0; i < NUM_GPIO; i++)                 /* PADS_BANK0 GPIOx: PUE bit 3, PDE bit 2 */
        if ((e->gpio.pads[i] >> (up ? 3 : 2)) & 1) m |= 1u << i;
    return m;
}

int emu_console_read(emu_t *e, char *buf, int max)
{
    int n = 0;
    while (n < max && e->con_rd != e->con_wr) buf[n++] = (char)e->con_ring[e->con_rd++ % sizeof e->con_ring];
    return n;
}

void emu_console_write(emu_t *e, int ch)
{
    uint8_t b = (uint8_t)(ch == '\n' ? '\r' : ch);
    if (usb_cdc_ready(e)) usb_host_send(e, b); else uart_rx_push(e, 0, b);
}

int emu_stopped(emu_t *e, char *reason, int max)
{
    if (!e->stop) return 0;
    if (reason && max > 0) snprintf(reason, (size_t)max, "%s", e->stop_reason);
    return 1;
}
