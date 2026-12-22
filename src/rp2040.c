/*
 * rp2040.c - Chip top level: construction, reset, the clk_sys cycle loop,
 * interrupt routing and idle fast-forward.
 *
 * Scheduling model: everything advances in lock-step on clk_sys.  Each cycle
 * both cores, both PIO blocks, the DMA and PWM are stepped once; the 1 us
 * timer tick is derived from the current clk_sys frequency.
 */
#include "rp2040.h"
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

rp2040_t *rp2040_create(uint32_t flash_size)
{
    rp2040_t *sys = calloc(1, sizeof *sys);
    if (!sys) return NULL;
    sys->flash_size = flash_size ? flash_size : FLASH_DEFAULT_SIZE;
    sys->flash = malloc(sys->flash_size);
    if (!sys->flash) { free(sys); return NULL; }
    memset(sys->flash, 0xff, sys->flash_size);       /* erased NOR flash */
    sys->hle_rom = true;
    sys->allow_reboot = true;
    for (int i = 0; i < 2; i++) { sys->core[i].sys = sys; sys->core[i].id = i; sys->uart[i].out = stdout; }
    for (int i = 0; i < 4; i++) sys->adc.volts[i] = -1.0;     /* follow the pad */
    sys->adc.temp_c = 27.0;
    sys->adc.vref = 3.3;
    bootrom_build(sys);
    rp2040_reset(sys, true);
    return sys;
}

void rp2040_destroy(rp2040_t *sys)
{
    if (!sys) return;
    free(sys->flash);
    free(sys);
}

void rp2040_reset(rp2040_t *sys, bool power_on)
{
    if (power_on) {
        memset(sys->sram, 0, sizeof sys->sram);
        memset(sys->xip_sram, 0, sizeof sys->xip_sram);
        memset(sys->stub, 0, sizeof sys->stub);
    }
    sysctl_reset(sys, power_on);
    sio_reset(sys);
    pio_reset(&sys->pio[0], 0);
    pio_reset(&sys->pio[1], 1);
    dma_reset(sys);
    timer_reset(sys);
    uart_reset(sys, 0);
    uart_reset(sys, 1);
    pwm_reset(sys);
    adc_reset(sys);
    rtc_reset(sys);
    spi_reset(sys, 0); spi_reset(sys, 1);
    i2c_reset(sys, 0); i2c_reset(sys, 1);
    usb_reset(sys);
    gpio_reset(sys);
    rp2040_update_clocks(sys);
    xip_cache_flush(sys);
    sys->next_tick_ps = sys->time_ps + sys->tick_ps;
    sys->stop = false;
    sys->exit_code = 0;
    sys->stop_reason[0] = 0;
    for (int i = 0; i < 2; i++) {
        cpu_reset(&sys->core[i]);
        bootrom_boot_core(&sys->core[i]);
    }
    sys->irq_dirty = sys->gpio_dirty = true;
}

void rp2040_stop(rp2040_t *sys, int code, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(sys->stop_reason, sizeof sys->stop_reason, fmt, ap);
    va_end(ap);
    sys->stop = true;
    sys->fast_break = true;
    sys->exit_code = code;
}

double rp2040_time_us(const rp2040_t *sys) { return (double)sys->time_ps / 1e6; }

void rp2040_uart_out(rp2040_t *sys, int idx, uint8_t ch)
{
    FILE *out = sys->uart[idx].out;
    if (out) { fputc(ch, out); if (ch == '\n') fflush(out); }
    if (sys->con_wr - sys->con_rd < sizeof sys->con_ring) sys->con_ring[sys->con_wr++ % sizeof sys->con_ring] = ch;
    if (sys->exit_on) {
        if (sys->uart_tail_len + 1 >= sizeof sys->uart_tail) {
            size_t keep = sizeof sys->uart_tail / 2;
            memmove(sys->uart_tail, sys->uart_tail + sys->uart_tail_len - keep, keep);
            sys->uart_tail_len = keep;
        }
        sys->uart_tail[sys->uart_tail_len++] = (char)ch;
        sys->uart_tail[sys->uart_tail_len] = 0;
        if (strstr(sys->uart_tail, sys->exit_on)) rp2040_stop(sys, 0, "found \"%s\" in UART output", sys->exit_on);
    }
}

/* ---------------- interrupt routing (DS 2.3.2) ------------------------- */
void rp2040_update_irqs(rp2040_t *sys)
{
    sys->irq_dirty = false;
    uint32_t common = 0;
    for (int i = 0; i < 4; i++) if (timer_irq(sys, i)) common |= 1u << (IRQ_TIMER0 + i);
    if (pwm_irq(sys))       common |= 1u << IRQ_PWM_WRAP;
    if (pio_irq(sys, 0, 0)) common |= 1u << IRQ_PIO0_0;
    if (pio_irq(sys, 0, 1)) common |= 1u << IRQ_PIO0_1;
    if (pio_irq(sys, 1, 0)) common |= 1u << IRQ_PIO1_0;
    if (pio_irq(sys, 1, 1)) common |= 1u << IRQ_PIO1_1;
    if (dma_irq(sys, 0))    common |= 1u << IRQ_DMA_0;
    if (dma_irq(sys, 1))    common |= 1u << IRQ_DMA_1;
    if (uart_irq(sys, 0))   common |= 1u << IRQ_UART0;
    if (uart_irq(sys, 1))   common |= 1u << IRQ_UART1;
    if (spi_irq(sys, 0))    common |= 1u << IRQ_SPI0;
    if (spi_irq(sys, 1))    common |= 1u << IRQ_SPI1;
    if (i2c_irq(sys, 0))    common |= 1u << IRQ_I2C0;
    if (i2c_irq(sys, 1))    common |= 1u << IRQ_I2C1;
    if (adc_irq(sys))       common |= 1u << IRQ_ADC_FIFO;
    if (rtc_irq(sys))       common |= 1u << IRQ_RTC;
    if (usb_irq(sys))       common |= 1u << IRQ_USBCTRL;

    for (int n = 0; n < 2; n++) {
        cpu_t *c = &sys->core[n];
        uint32_t lines = common;
        if (gpio_irq(sys, n)) lines |= 1u << IRQ_IO_BANK0;
        if (sio_irq(sys, n))  lines |= 1u << (IRQ_SIO_PROC0 + n);
        uint32_t active = (uint32_t)(c->exc_active >> 16);
        uint32_t newp = lines & ~active;
        if (lines != c->irq_lines || (newp & ~(uint32_t)(c->exc_pending >> 16))) {
            c->exc_pending |= (uint64_t)newp << 16;
            c->irq_check = true;
        }
        c->irq_lines = lines;
        /* SYSCFG.PROCn_NMI_MASK routes selected IRQs to NMI (level, re-pended
           on exit while still asserted) */
        bool nmi = (lines & sys->ctl.syscfg[n]) != 0;
        if (nmi && !c->nmi_line && !(c->exc_active & (1ull << 2))) { c->exc_pending |= 1ull << 2; c->irq_check = true; }
        c->nmi_line = nmi;
    }
}

/* ---------------- idle fast-forward ------------------------------------ */
static bool core_idle(cpu_t *c)
{
    switch (c->state) {
    case CPU_OFF: case CPU_LOCKUP: return true;
    case CPU_ROM_WAIT: return c->sys->sio.fifo_cnt[c->id] == 0;
    case CPU_SLEEP:
        if (c->syst_csr & 1) return false;
        if (c->sleep_is_wfe && c->event_reg) return false;
        return !cpu_wants_wake(c);
    default: return false;
    }
}

static void advance_us(rp2040_t *sys)
{
    timer_tick_us(sys);
    watchdog_tick_us(sys);
    cpu_systick_ref_tick(&sys->core[0]);
    cpu_systick_ref_tick(&sys->core[1]);
}

/* If nothing can happen until the next timer alarm, jump straight to it. */
static void try_fast_forward(rp2040_t *sys, uint64_t cycles_left)
{
    if (!core_idle(&sys->core[0]) || !core_idle(&sys->core[1])) return;
    if (pio_active(&sys->pio[0]) || pio_active(&sys->pio[1])) return;
    if (dma_active(sys) || sys->pwm.en || (sys->ctl.wd_ctrl & (1u << 30))) return;
    for (int i = 0; i < 8; i++) if (sys->pwm.s[i].csr & 1) return;
    if (!sys->tick_ps || !rtc_idle(sys) || !adc_idle(sys) || !uart_idle(sys) || !usb_idle(sys) ||
        !spi_idle(sys) || !i2c_idle(sys)) return;
    int64_t ticks = timer_us_to_next_alarm(sys);
    uint64_t max_ticks = cycles_left * sys->ps_per_cycle / sys->tick_ps;
    uint64_t evs[2] = { rtc_next_event_ps(sys), usb_next_event_ps(sys) };
    for (int i = 0; i < 2; i++) {
        if (evs[i] == UINT64_MAX) continue;
        uint64_t t = evs[i] > sys->time_ps ? (evs[i] - sys->time_ps) / sys->tick_ps : 0;
        if (t < max_ticks) max_ticks = t;
    }
    if (ticks < 0 || (uint64_t)ticks > max_ticks) ticks = (int64_t)max_ticks;   /* nothing armed: idle until limit */
    if (ticks <= 2) return;
    uint64_t skip = (uint64_t)ticks - 1;
    if (!sys->timer.pause) sys->timer.time += skip;
    uint64_t ps = skip * sys->tick_ps;
    sys->cycles += ps / sys->ps_per_cycle;
    sys->time_ps += ps;
    sys->next_tick_ps += ps;
}

/* slow peripherals clocked from clk_peri / clk_adc / clk_rtc / clk_usb */
static void periph_step(rp2040_t *sys)
{
    for (int i = 0; i < 2; i++) {
        uart_t *u = &sys->uart[i];
        if (u->tx_busy || u->tx_cnt || u->host_busy || u->host_cnt || u->rx_active ||
            ((u->cr & 1) && (sys->gpio.in != u->last_in || (u->rx_cnt && !(u->ris & 0x40)) || (u->cr & 0x80))))
            uart_step(sys, i);
        if (sys->spi[i].cr1 & 2) spi_step(sys, i);
        if ((sys->i2c[i].enable & 1) || sys->i2c[i].op) i2c_step(sys, i);
    }
    if (sys->adc.busy || (sys->adc.cs & 8)) adc_step(sys);
    if ((sys->rtc.ctrl & 1) && sys->time_ps >= sys->rtc.next_ps) rtc_step(sys);
    if (sys->usb_active) usb_step(sys);
}

/* ---------------- CPU-only fast loop ----------------------------------- */
/* When every block other than the cores is provably doing nothing on the
   coming cycles, the lock-step body reduces to the cores alone.  quiet()
   checks exactly the conditions under which each per-cycle step in
   rp2040_run() is a no-op and returns the earliest time at which a
   time-driven block (timer tick, RTC, ADC, USB host) acts.  Any register
   access, core sleep/wake or event ends the fast loop at the cycle it
   happens, and the remainder of that cycle runs through the normal body, so
   the result is cycle-for-cycle identical to pure lock-step. */
static inline uint64_t min64(uint64_t a, uint64_t b) { return a < b ? a : b; }

/* A core that is not running and will stay parked unless something outside
   the cores happens (which would end the fast loop first). */
static bool core_parked(rp2040_t *sys, cpu_t *c)
{
    if (c->stall || (c->syst_csr & 1)) return false;
    switch (c->state) {
    case CPU_OFF: case CPU_LOCKUP: return true;
    case CPU_ROM_WAIT: return sys->sio.fifo_cnt[1] == 0;
    case CPU_SLEEP: return !(c->sleep_is_wfe && c->event_reg) && !cpu_wants_wake(c);
    default: return false;
    }
}

static bool quiet(rp2040_t *sys, uint64_t *deadline)
{
    if (sys->stop || sys->lockstep || sys->irq_dirty || sys->gpio_dirty || sys->dma_busy || sys->pwm_running) return false;
    if (((sys->pio[0].ctrl & 0xf) && !pio_frozen(&sys->pio[0])) ||
        ((sys->pio[1].ctrl & 0xf) && !pio_frozen(&sys->pio[1]))) return false;
    uint32_t in = sys->gpio.in;
    if (sys->gpio.in_d1 != in || sys->gpio.in_d2 != in) return false;
    uint64_t d = sys->tick_ps ? sys->next_tick_ps : UINT64_MAX;
    for (int i = 0; i < 2; i++) {                  /* same gate as periph_step() */
        uart_t *u = &sys->uart[i];
        if (u->tx_busy || u->tx_cnt || u->host_busy || u->host_cnt || u->rx_active ||
            ((u->cr & 1) && (in != u->last_in || (u->rx_cnt && !(u->ris & 0x40)) || (u->cr & 0x80)))) {
            uint64_t t = uart_quiet_until(sys, i);
            if (!t) return false;
            d = min64(d, t);
        }
    }
    if ((sys->spi[0].cr1 | sys->spi[1].cr1) & 2) d = min64(d, spi_quiet_until(sys));
    if (((sys->i2c[0].enable | sys->i2c[1].enable) & 1) || sys->i2c[0].op || sys->i2c[1].op) d = min64(d, i2c_quiet_until(sys));
    if (sys->usb_active) d = min64(d, usb_quiet_until(sys));
    if (sys->adc.busy) d = min64(d, sys->adc.done_ps);
    else if (sys->adc.cs & 8) d = min64(d, sys->adc.next_start_ps);
    if (sys->rtc.ctrl & 1) d = min64(d, sys->rtc.next_ps);
    *deadline = d;
    return true;
}

/* Runs whole cycles in which only the cores do anything.  Returns 0 if it
   could not start, 1 after whole cycles, 2 when a core touched something
   mid-cycle: the cores' half of that cycle is done and the caller finishes
   it with the rest of the lock-step body. */
static int fast_cycles(rp2040_t *sys, uint64_t end);

static int fast_run(rp2040_t *sys, uint64_t end)
{
    uint64_t c0 = sys->cycles;
    uint32_t en[2] = { sys->pio[0].ctrl & 0xf, sys->pio[1].ctrl & 0xf };   /* as they were on entry */
    int r = fast_cycles(sys, end);
    if (r) {               /* frozen PIO: catch the dividers up on the whole cycles run */
        uint64_t k = sys->cycles - c0;
        for (int i = 0; i < 2; i++) if (en[i]) pio_skip(&sys->pio[i], en[i], k);
    }
    return r;
}

static int fast_cycles(rp2040_t *sys, uint64_t end)
{
    uint64_t deadline;
    if (!quiet(sys, &deadline)) return 0;
    cpu_t *c0 = &sys->core[0], *c1 = &sys->core[1];
    bool run0 = !core_parked(sys, c0), run1 = !core_parked(sys, c1);
    if (!run0 && !run1) return 0;                  /* both parked: fast-forward instead */
    uint64_t ppc = sys->ps_per_cycle, now = sys->time_ps;
    if (now + ppc >= deadline) return 0;
    uint64_t n = (deadline - now - 1) / ppc;       /* cycles ending strictly before deadline */
    if (n > end - sys->cycles) n = end - sys->cycles;
    if (!n) return 0;
    uint64_t c = sys->cycles, stop = c + n;
    sys->fast_break = false;
    /* cycles and time_ps stay exact on every cycle: register reads that
       depend on them see the same values as in lock-step */
    if (run0 && run1) {
        for (; c < stop; c++, sys->time_ps += ppc) {
            sys->cycles = c;
            cpu_cycle(c0); cpu_cycle(c1);
            if (sys->fast_break) return 2;
        }
    } else {
        if (cpu_run_alone(run0 ? c0 : c1, stop)) {
            /* core 1 takes its slot after core 0 in the same cycle:
               core 0 may just have woken it (SEV, FIFO push) */
            if (run0) cpu_cycle(c1);
            return 2;
        }
        return 1;
    }
    sys->cycles = stop;
    return 1;
}

/* ---------------- main loop -------------------------------------------- */
uint64_t rp2040_run(rp2040_t *sys, uint64_t max_cycles)
{
    uint64_t start = sys->cycles, end = start + max_cycles;
    while (sys->cycles < end) {
        if (sys->stop) {
            if (sys->exit_code == -1 && sys->allow_reboot) {
                if (sys->trace) fprintf(stderr, "[rp2040] reboot: %s\n", sys->stop_reason);
                rp2040_reset(sys, false);
                continue;
            }
            break;
        }
        int f = fast_run(sys, end);
        if (f == 1) continue;
        if (f == 0) {
            cpu_cycle(&sys->core[0]);
            cpu_cycle(&sys->core[1]);
        }
        if (sys->pio[0].ctrl & 0xf) pio_step(sys, 0);
        if (sys->pio[1].ctrl & 0xf) pio_step(sys, 1);
        if (sys->dma_busy) dma_step(sys);
        if (sys->pwm_running) pwm_step(sys);

        sys->cycles++;
        sys->time_ps += sys->ps_per_cycle;
        if (sys->tick_ps && sys->time_ps >= sys->next_tick_ps) { sys->next_tick_ps += sys->tick_ps; advance_us(sys); }
        periph_step(sys);

        if (sys->gpio_dirty) gpio_update(sys);
        sys->gpio.in_d2 = sys->gpio.in_d1;        /* input synchronisers */
        sys->gpio.in_d1 = sys->gpio.in;
        if (sys->irq_dirty) rp2040_update_irqs(sys);

        if (sys->core[0].state != CPU_RUN && sys->core[1].state != CPU_RUN)
            try_fast_forward(sys, end - sys->cycles);
    }
    return sys->cycles - start;
}
