/*
 * selftest.c - on-target self test for the RP2040 emulator.
 * Every check prints "PASS <name>" or "FAIL <name> ..." on UART0, and the
 * program ends with "SELFTEST DONE pass=<n> fail=<m>".
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "hardware/clocks.h"
#include "hardware/divider.h"
#include "hardware/dma.h"
#include "hardware/flash.h"
#include "hardware/interp.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/structs/systick.h"
#include "hardware/watchdog.h"
#include "selftest.pio.h"

static int passes, fails;
#define CHECK(name, cond, ...) do { \
    if (cond) { passes++; printf("PASS %s\n", name); } \
    else { fails++; printf("FAIL %s: ", name); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---------------------------------------------------------------- CPU */
static int __attribute__((noinline)) fib(int n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }

static void test_cpu(void)
{
    CHECK("cpu.recursion", fib(20) == 6765, "fib(20)=%d", fib(20));
    volatile int32_t a = -1234567, b = 89;
    CHECK("cpu.sdiv", a / b == -13871 && a % b == -48, "%ld %ld", (long)(a / b), (long)(a % b));
    volatile uint64_t x = 0x123456789abcdefull, y = 0xfedcba987ull;
    CHECK("cpu.u64", x * 3 + y == 0x369d0468acf1354ull, "u64 mismatch");
    CHECK("cpu.u64div", x / 1000 == 81985529216486ull, "%llu", (unsigned long long)(x / 1000));
    volatile uint32_t v = 0x80000001u;
    CHECK("cpu.clz", __builtin_clz(v >> 4) == 4 && __builtin_ctz(v << 3) == 3, "clz/ctz");
    CHECK("cpu.popcount", __builtin_popcount(0xf0f0f0f1u) == 17, "popcount");
    divmod_result_t r = hw_divider_divmod_s32(-100, 7);
    CHECK("sio.divider", to_quotient_s32(r) == -14 && to_remainder_s32(r) == -2, "q=%ld r=%ld",
          (long)to_quotient_s32(r), (long)to_remainder_s32(r));
}

/* ---------------------------------------------------------------- float */
static void test_float(void)
{
    volatile float f = 2.0f;
    volatile double d = 2.0;
    CHECK("float.sqrt", fabsf(sqrtf(f) - 1.41421356f) < 1e-6f, "%f", (double)sqrtf(f));
    CHECK("float.sin", fabsf(sinf(f) - 0.9092974f) < 1e-5f, "%f", (double)sinf(f));
    CHECK("double.exp", fabs(exp(d) - 7.38905609893065) < 1e-12, "%.15f", exp(d));
    CHECK("double.atan2", fabs(atan2(d, 1.0) - 1.1071487177940904) < 1e-12, "%.15f", atan2(d, 1.0));
    char buf[64];
    snprintf(buf, sizeof buf, "%.3f %d %e", 3.14159, (int)(f * 10.5f), 1234.5);
    CHECK("float.printf", !strcmp(buf, "3.142 21 1.234500e+03"), "'%s'", buf);
    CHECK("float.conv", (int)(-2.5f) == -2 && (unsigned)(3.99f) == 3u && (float)(int64_t)-7 == -7.0f, "conv");
}

/* ---------------------------------------------------------------- timer */
static volatile int alarm_fired;
static int64_t alarm_cb(alarm_id_t id, void *user) { alarm_fired++; return 0; }

static void test_timer(void)
{
    uint64_t t0 = time_us_64();
    sleep_ms(10);
    uint64_t dt = time_us_64() - t0;
    CHECK("timer.sleep_ms", dt >= 10000 && dt < 10100, "dt=%llu", (unsigned long long)dt);
    add_alarm_in_us(500, alarm_cb, NULL, false);
    busy_wait_us(1000);
    CHECK("timer.alarm_irq", alarm_fired == 1, "fired=%d", alarm_fired);
    CHECK("clocks.sys", clock_get_hz(clk_sys) == 125000000u, "%lu", (unsigned long)clock_get_hz(clk_sys));
}

/* ---------------------------------------------------------------- systick */
static volatile uint32_t systicks;
void isr_systick(void) { systicks++; }

static void test_systick(void)
{
    systick_hw->rvr = 12500 - 1;        /* 100 us at 125 MHz */
    systick_hw->cvr = 0;
    systick_hw->csr = 0x7;              /* processor clock, TICKINT, ENABLE */
    busy_wait_us(1000);
    systick_hw->csr = 0;
    CHECK("cpu.systick", systicks >= 9 && systicks <= 11, "ticks=%lu", (unsigned long)systicks);
}

/* ---------------------------------------------------------------- GPIO */
static volatile int gpio_edges;
static void gpio_cb(uint gpio, uint32_t events) { if (events & GPIO_IRQ_EDGE_RISE) gpio_edges++; }

static void test_gpio(void)
{
    gpio_init(20);
    gpio_set_dir(20, GPIO_OUT);
    gpio_put(20, 1);
    bool hi = gpio_get(20);
    gpio_put(20, 0);
    bool lo = gpio_get(20);
    CHECK("gpio.sio_loopback", hi && !lo, "hi=%d lo=%d", hi, lo);

    gpio_init(21);
    gpio_pull_up(21);
    bool pu = gpio_get(21);
    gpio_pull_down(21);
    bool pd = gpio_get(21);
    CHECK("gpio.pulls", pu && !pd, "pu=%d pd=%d", pu, pd);

    gpio_set_irq_enabled_with_callback(20, GPIO_IRQ_EDGE_RISE, true, gpio_cb);
    for (int i = 0; i < 5; i++) { gpio_put(20, 1); busy_wait_us(2); gpio_put(20, 0); busy_wait_us(2); }
    CHECK("gpio.edge_irq", gpio_edges == 5, "edges=%d", gpio_edges);
}

/* ---------------------------------------------------------------- multicore */
static spin_lock_t *lock;
static volatile uint32_t shared_counter;

static void core1_main(void)
{
    for (;;) {
        uint32_t v = multicore_fifo_pop_blocking();
        if (v == 0xdead) break;
        multicore_fifo_push_blocking(v * v + get_core_num());
    }
    for (int i = 0; i < 1000; i++) {
        uint32_t s = spin_lock_blocking(lock);
        shared_counter++;
        spin_unlock(lock, s);
    }
    multicore_fifo_push_blocking(0xd0e);
}

static void test_multicore(void)
{
    lock = spin_lock_init(spin_lock_claim_unused(true));
    multicore_launch_core1(core1_main);
    bool ok = true;
    for (uint32_t i = 1; i <= 10; i++) {
        multicore_fifo_push_blocking(i);
        uint32_t r = multicore_fifo_pop_blocking();
        if (r != i * i + 1) { ok = false; printf("  got %lu for %lu\n", (unsigned long)r, (unsigned long)i); }
    }
    CHECK("multicore.fifo", ok, "echo mismatch");
    multicore_fifo_push_blocking(0xdead);
    for (int i = 0; i < 1000; i++) {
        uint32_t s = spin_lock_blocking(lock);
        shared_counter++;
        spin_unlock(lock, s);
    }
    uint32_t done = multicore_fifo_pop_blocking();
    CHECK("multicore.spinlock", done == 0xd0e && shared_counter == 2000, "counter=%lu", (unsigned long)shared_counter);
    multicore_reset_core1();
}

/* ---------------------------------------------------------------- DMA */
static volatile int dma_irqs;
static void dma_handler(void) { dma_hw->ints0 = dma_hw->ints0; dma_irqs++; }

static void test_dma(void)
{
    static uint32_t src[64], dst[64], dst2[64];
    for (int i = 0; i < 64; i++) src[i] = 0x1000u * i + 7;
    int a = dma_claim_unused_channel(true), b = dma_claim_unused_channel(true);

    dma_channel_config cb = dma_channel_get_default_config(b);
    channel_config_set_write_increment(&cb, true);
    dma_channel_configure(b, &cb, dst2, dst, 64, false);
    dma_channel_set_irq0_enabled(b, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    dma_channel_config ca = dma_channel_get_default_config(a);
    channel_config_set_write_increment(&ca, true);
    channel_config_set_chain_to(&ca, b);
    dma_channel_configure(a, &ca, dst, src, 64, true);
    dma_channel_wait_for_finish_blocking(a);
    while (dma_channel_is_busy(b)) tight_loop_contents();
    busy_wait_us(5);
    CHECK("dma.memcpy_chain", !memcmp(src, dst, sizeof src) && !memcmp(src, dst2, sizeof src) && dma_irqs == 1,
          "irqs=%d", dma_irqs);

    /* byte transfers with ring on the read side */
    static uint8_t pat[4] __attribute__((aligned(4))) = { 1, 2, 3, 4 };
    static uint8_t out[16];
    dma_channel_config cc = dma_channel_get_default_config(a);
    channel_config_set_transfer_data_size(&cc, DMA_SIZE_8);
    channel_config_set_write_increment(&cc, true);
    channel_config_set_ring(&cc, false, 2);
    dma_channel_configure(a, &cc, out, pat, 16, true);
    dma_channel_wait_for_finish_blocking(a);
    CHECK("dma.ring", out[0] == 1 && out[5] == 2 && out[15] == 4, "%d %d %d", out[0], out[5], out[15]);
    irq_set_enabled(DMA_IRQ_0, false);
    dma_channel_unclaim(a); dma_channel_unclaim(b);
}

/* ---------------------------------------------------------------- PWM */
static volatile int pwm_wraps;
static void pwm_handler(void) { pwm_clear_irq(0); pwm_wraps++; }

static void test_pwm(void)
{
    gpio_set_function(0, GPIO_FUNC_PWM);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_wrap(&c, 1249);      /* 125 MHz / 1250 = 100 kHz */
    pwm_init(0, &c, false);
    pwm_set_chan_level(0, PWM_CHAN_A, 625);
    pwm_clear_irq(0);
    pwm_set_irq_enabled(0, true);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, pwm_handler);
    irq_set_enabled(PWM_IRQ_WRAP, true);
    pwm_set_enabled(0, true);
    busy_wait_us(1000);
    pwm_set_enabled(0, false);
    irq_set_enabled(PWM_IRQ_WRAP, false);
    CHECK("pwm.wrap_irq", pwm_wraps >= 99 && pwm_wraps <= 101, "wraps=%d", pwm_wraps);
    gpio_set_function(0, GPIO_FUNC_UART);
}

/* ---------------------------------------------------------------- interp */
static void test_interp(void)
{
    interp_config cfg = interp_default_config();
    interp_config_set_shift(&cfg, 2);
    interp_config_set_mask(&cfg, 0, 3);
    interp_set_config(interp0, 0, &cfg);
    interp0->accum[0] = 0x2d;            /* (0x2d >> 2) & 0xf = 0xb */
    interp0->base[0] = 100;
    uint32_t r = interp0->peek[0];
    CHECK("interp.lane", r == 111, "r=%lu", (unsigned long)r);
}

/* ---------------------------------------------------------------- PIO */
static volatile int pio_irq_seen;
static void pio_handler(void) { pio_irq_seen++; pio_interrupt_clear(pio1, 0); }

static void test_pio(void)
{
    PIO p = pio0;
    /* invert */
    uint off = pio_add_program(p, &invert_program);
    pio_sm_config c = invert_program_get_default_config(off);
    pio_sm_init(p, 0, off, &c);
    pio_sm_set_enabled(p, 0, true);
    pio_sm_put_blocking(p, 0, 0x12345678u);
    uint32_t r = pio_sm_get_blocking(p, 0);
    CHECK("pio.invert", r == ~0x12345678u, "r=%08lx", (unsigned long)r);

    /* DMA into and out of the invert program */
    static uint32_t in[32], out[32];
    for (int i = 0; i < 32; i++) in[i] = i * 0x01010101u;
    int tx = dma_claim_unused_channel(true), rx = dma_claim_unused_channel(true);
    dma_channel_config ct = dma_channel_get_default_config(tx);
    channel_config_set_dreq(&ct, pio_get_dreq(p, 0, true));
    dma_channel_config cr = dma_channel_get_default_config(rx);
    channel_config_set_read_increment(&cr, false);
    channel_config_set_write_increment(&cr, true);
    channel_config_set_dreq(&cr, pio_get_dreq(p, 0, false));
    dma_channel_configure(rx, &cr, out, &p->rxf[0], 32, true);
    dma_channel_configure(tx, &ct, &p->txf[0], in, 32, true);
    dma_channel_wait_for_finish_blocking(rx);
    bool ok = true;
    for (int i = 0; i < 32; i++) if (out[i] != ~in[i]) ok = false;
    CHECK("pio.dma", ok, "out[1]=%08lx", (unsigned long)out[1]);
    dma_channel_unclaim(tx); dma_channel_unclaim(rx);
    pio_sm_set_enabled(p, 0, false);

    /* popcount: JMP conditions + OSRE */
    uint off2 = pio_add_program(p, &popcnt_program);
    pio_sm_config c2 = popcnt_program_get_default_config(off2);
    sm_config_set_out_shift(&c2, true, false, 32);
    pio_sm_init(p, 1, off2, &c2);
    pio_sm_set_enabled(p, 1, true);
    const uint32_t vals[] = { 0, 1, 0xffffffffu, 0x80000001u, 0x12345678u };
    ok = true;
    for (int i = 0; i < 5; i++) {
        pio_sm_put_blocking(p, 1, vals[i]);
        uint32_t n = pio_sm_get_blocking(p, 1);
        if (n != (uint32_t)__builtin_popcount(vals[i])) { ok = false; printf("  popcnt(%08lx)=%lu\n", (unsigned long)vals[i], (unsigned long)n); }
    }
    CHECK("pio.popcnt", ok, "mismatch");
    pio_sm_set_enabled(p, 1, false);

    /* EXEC from the CPU */
    pio_sm_exec(p, 2, pio_encode_set(pio_x, 21));
    pio_sm_exec(p, 2, pio_encode_mov(pio_isr, pio_x));
    pio_sm_exec(p, 2, pio_encode_push(false, false));
    r = pio_sm_get(p, 2);
    CHECK("pio.exec", r == 21, "r=%lu", (unsigned long)r);

    /* square wave on GPIO 10, count rising edges through a GPIO IRQ */
    uint off3 = pio_add_program(p, &sqwave_program);
    pio_sm_config c3 = sqwave_program_get_default_config(off3);
    sm_config_set_set_pins(&c3, 10, 1);
    sm_config_set_clkdiv(&c3, 125.0f);          /* 1 MHz SM clock -> 125 kHz wave */
    pio_gpio_init(p, 10);
    pio_sm_set_consecutive_pindirs(p, 3, 10, 1, true);
    pio_sm_init(p, 3, off3, &c3);
    gpio_edges = 0;
    gpio_set_irq_enabled(10, GPIO_IRQ_EDGE_RISE, true);
    pio_sm_set_enabled(p, 3, true);
    busy_wait_us(1000);
    pio_sm_set_enabled(p, 3, false);
    gpio_set_irq_enabled(10, GPIO_IRQ_EDGE_RISE, false);
    CHECK("pio.sqwave_clkdiv", gpio_edges >= 124 && gpio_edges <= 126, "edges=%d", gpio_edges);

    /* input sampling with autopush: SIO drives GPIO 12..19 */
    PIO q = pio1;
    for (int g = 12; g < 20; g++) { gpio_init(g); gpio_set_dir(g, GPIO_OUT); }
    gpio_put_masked(0xffu << 12, 0x5au << 12);
    uint off4 = pio_add_program(q, &sample_program);
    pio_sm_config c4 = sample_program_get_default_config(off4);
    sm_config_set_in_pins(&c4, 12);
    sm_config_set_in_shift(&c4, false, true, 32);
    pio_sm_init(q, 0, off4, &c4);
    pio_sm_set_enabled(q, 0, true);
    r = pio_sm_get_blocking(q, 0);
    pio_sm_set_enabled(q, 0, false);
    CHECK("pio.in_autopush", r == 0x5a5a5a5au, "r=%08lx", (unsigned long)r);

    /* IRQ wait + system interrupt */
    uint off5 = pio_add_program(q, &irqsig_program);
    pio_sm_config c5 = irqsig_program_get_default_config(off5);
    pio_sm_init(q, 1, off5, &c5);
    pio_set_irq0_source_enabled(q, pis_interrupt0, true);
    irq_set_exclusive_handler(PIO1_IRQ_0, pio_handler);
    irq_set_enabled(PIO1_IRQ_0, true);
    pio_sm_set_enabled(q, 1, true);
    pio_sm_put_blocking(q, 1, 0xcafe);
    r = pio_sm_get_blocking(q, 1);
    CHECK("pio.irq_wait", r == 0xcafe && pio_irq_seen == 1, "r=%lx irqs=%d", (unsigned long)r, pio_irq_seen);
    irq_set_enabled(PIO1_IRQ_0, false);
    pio_sm_set_enabled(q, 1, false);

    /* side-set with delay: high pulse of 8 SM cycles per word */
    uint off6 = pio_add_program(q, &sidepulse_program);
    pio_sm_config c6 = sidepulse_program_get_default_config(off6);
    sm_config_set_sideset_pins(&c6, 11);
    pio_gpio_init(q, 11);
    pio_sm_set_consecutive_pindirs(q, 2, 11, 1, true);
    pio_sm_init(q, 2, off6, &c6);
    pio_sm_set_enabled(q, 2, true);
    gpio_edges = 0;
    gpio_set_irq_enabled(11, GPIO_IRQ_EDGE_RISE, true);
    for (int i = 0; i < 7; i++) pio_sm_put_blocking(q, 2, i);
    busy_wait_us(10);
    gpio_set_irq_enabled(11, GPIO_IRQ_EDGE_RISE, false);
    CHECK("pio.sideset", gpio_edges == 7, "edges=%d", gpio_edges);
    pio_sm_set_enabled(q, 2, false);
}

/* ---------------------------------------------------------------- flash */
static void test_flash(void)
{
    const uint32_t off = PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE;
    static uint8_t page[FLASH_PAGE_SIZE];
    for (int i = 0; i < FLASH_PAGE_SIZE; i++) page[i] = (uint8_t)(i ^ 0xa5);
    uint32_t s = save_and_disable_interrupts();
    flash_range_erase(off, FLASH_SECTOR_SIZE);
    flash_range_program(off, page, FLASH_PAGE_SIZE);
    restore_interrupts(s);
    const uint8_t *xip = (const uint8_t *)(XIP_BASE + off);
    CHECK("flash.program", !memcmp(xip, page, FLASH_PAGE_SIZE) && xip[FLASH_PAGE_SIZE] == 0xff, "xip mismatch");
}

int main(void)
{
    stdio_init_all();
    if (watchdog_caused_reboot() && watchdog_hw->scratch[0] == 0x5e1f7e57u) {
        passes = (int)watchdog_hw->scratch[1]; fails = (int)watchdog_hw->scratch[2];
        CHECK("watchdog.reboot", true, "");
        printf("SELFTEST DONE pass=%d fail=%d\n", passes, fails);
        return 0;
    }
    printf("RP2040 emulator self test\n");
    test_cpu();
    test_float();
    test_timer();
    test_systick();
    test_gpio();
    test_multicore();
    test_dma();
    test_pwm();
    test_interp();
    test_pio();
    test_flash();
    /* last: reboot through the watchdog, results survive in scratch registers */
    watchdog_hw->scratch[0] = 0x5e1f7e57u;
    watchdog_hw->scratch[1] = (uint32_t)passes;
    watchdog_hw->scratch[2] = (uint32_t)fails;
    watchdog_reboot(0, 0, 1);
    for (;;) tight_loop_contents();
}
