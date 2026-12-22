/*
 * periph_test.c - self test for the serial, analogue and timing peripherals.
 * Run with:  --adc 0=1.65 --i2c 0:eeprom@0x50 --spi-mem 1:13
 * Ends with "PERIPH DONE pass=<n> fail=<m>".
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/interp.h"
#include "hardware/irq.h"
#include "hardware/pwm.h"
#include "hardware/rtc.h"
#include "hardware/spi.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "hardware/structs/syscfg.h"
#include "hardware/structs/iobank0.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/timer.h"
#include "hardware/structs/xip_ctrl.h"
#include "hardware/exception.h"

static int passes, fails;
#define CHECK(name, cond, ...) do { \
    if (cond) { passes++; printf("PASS %s\n", name); } \
    else { fails++; printf("FAIL %s: ", name); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ---------------------------------------------------------------- UART */
static void test_uart(void)
{
    uart_init(uart1, 115200);
    uart_get_hw(uart1)->cr |= UART_UARTCR_LBE_BITS;        /* internal loopback */
    while (uart_is_readable(uart1)) (void)uart_getc(uart1);
    uint64_t t0 = time_us_64();
    uart_write_blocking(uart1, (const uint8_t *)"0123456789", 10);
    char got[11] = {0};
    for (int i = 0; i < 10; i++) got[i] = (char)uart_getc(uart1);
    uint64_t dt = time_us_64() - t0;
    /* 10 frames x 10 bits at 115200 baud = 868 us */
    CHECK("uart.loopback", !strcmp(got, "0123456789"), "'%s'", got);
    CHECK("uart.baud_timing", dt >= 860 && dt <= 900, "dt=%llu us", (unsigned long long)dt);

    uart_set_break(uart1, true);
    busy_wait_us(500);
    uart_set_break(uart1, false);
    busy_wait_us(200);
    uint32_t dr = uart_get_hw(uart1)->dr;
    CHECK("uart.break", (dr & UART_UARTDR_BE_BITS) && (dr & 0xff) == 0, "dr=%03lx", (unsigned long)dr);

    uart_set_format(uart1, 8, 1, UART_PARITY_EVEN);
    uart_putc_raw(uart1, 0x55);
    dr = uart_getc(uart1);
    CHECK("uart.parity_ok", !(uart_get_hw(uart1)->rsr & 0xf) && dr == 0x55, "rsr=%lx", (unsigned long)uart_get_hw(uart1)->rsr);
    uart_deinit(uart1);
}

/* ---------------------------------------------------------------- ADC */
static void test_adc(void)
{
    adc_init();
    adc_set_temp_sensor_enabled(true);
    adc_select_input(4);
    uint16_t t = adc_read();
    float v = t * 3.3f / 4096, temp = 27.0f - (v - 0.706f) / 0.001721f;
    CHECK("adc.temp_sensor", temp > 26.0f && temp < 28.0f, "raw=%u temp=%.2f", t, (double)temp);

    adc_gpio_init(26);
    adc_select_input(0);
    uint16_t a = adc_read();
    CHECK("adc.gpio26", a >= 2046 && a <= 2050, "raw=%u (run with --adc 0=1.65)", a);

    adc_fifo_setup(true, false, 1, false, false);
    adc_set_round_robin(0x11);                            /* AIN0 and AIN4 */
    adc_select_input(0);
    adc_set_clkdiv(0);
    uint64_t t0 = time_us_64();
    adc_run(true);
    uint16_t s[8];
    for (int i = 0; i < 8; i++) s[i] = adc_fifo_get_blocking();
    adc_run(false);
    uint64_t dt = time_us_64() - t0;
    adc_fifo_drain();
    adc_set_round_robin(0);
    CHECK("adc.round_robin", s[0] == a && s[1] == t && s[2] == a && s[3] == t, "%u %u %u %u", s[0], s[1], s[2], s[3]);
    CHECK("adc.rate_500ksps", dt >= 15 && dt <= 19, "8 samples in %llu us", (unsigned long long)dt);
}

/* ---------------------------------------------------------------- RTC */
static volatile int rtc_alarms;
static void rtc_cb(void) { rtc_alarms++; }

static void test_rtc(void)
{
    datetime_t t = { .year = 2024, .month = 2, .day = 28, .dotw = 3, .hour = 23, .min = 59, .sec = 58 };
    rtc_init();
    rtc_set_datetime(&t);
    busy_wait_us(100);
    datetime_t al = { .year = -1, .month = -1, .day = 29, .dotw = -1, .hour = 0, .min = 0, .sec = 1 };
    rtc_set_alarm(&al, rtc_cb);
    sleep_ms(3100);
    datetime_t now;
    rtc_get_datetime(&now);
    CHECK("rtc.leap_rollover", now.year == 2024 && now.month == 2 && now.day == 29 && now.hour == 0 &&
          now.min == 0 && now.sec == 1 && now.dotw == 4,
          "%d-%d-%d %d %d:%d:%d", now.year, now.month, now.day, now.dotw, now.hour, now.min, now.sec);
    CHECK("rtc.alarm_irq", rtc_alarms == 1, "alarms=%d", rtc_alarms);
}

/* ---------------------------------------------------------------- SPI */
static void test_spi(void)
{
    spi_init(spi0, 1000000);
    spi_get_hw(spi0)->cr1 |= SPI_SSPCR1_LBM_BITS;
    uint8_t tx[4] = { 0xde, 0xad, 0xbe, 0xef }, rx[4] = { 0 };
    uint64_t t0 = time_us_64();
    spi_write_read_blocking(spi0, tx, rx, 4);
    uint64_t dt = time_us_64() - t0;
    CHECK("spi.loopback", !memcmp(tx, rx, 4), "%02x%02x%02x%02x", rx[0], rx[1], rx[2], rx[3]);
    CHECK("spi.bitrate", dt >= 32 && dt <= 40, "4 bytes at 1 MHz in %llu us", (unsigned long long)dt);
    spi_deinit(spi0);

    /* 25xx EEPROM on SPI1: SCK 10, MOSI 11, MISO 12, CS GPIO13 */
    spi_init(spi1, 4000000);
    gpio_set_function(10, GPIO_FUNC_SPI);
    gpio_set_function(11, GPIO_FUNC_SPI);
    gpio_set_function(12, GPIO_FUNC_SPI);
    gpio_init(13); gpio_set_dir(13, GPIO_OUT); gpio_put(13, 1);
    uint8_t wren = 0x06, wr[8] = { 0x02, 0x01, 0x00, 'h', 'e', 'l', 'l', 'o' }, rd[3] = { 0x03, 0x01, 0x00 }, buf[5] = { 0 };
    gpio_put(13, 0); spi_write_blocking(spi1, &wren, 1); gpio_put(13, 1);
    gpio_put(13, 0); spi_write_blocking(spi1, wr, 8); gpio_put(13, 1);
    gpio_put(13, 0); spi_write_blocking(spi1, rd, 3); spi_read_blocking(spi1, 0, buf, 5); gpio_put(13, 1);
    CHECK("spi.eeprom", !memcmp(buf, "hello", 5), "'%.5s' (run with --spi-mem 1:13)", buf);
}

/* ---------------------------------------------------------------- I2C */
static void test_i2c(void)
{
    i2c_init(i2c0, 400000);
    gpio_set_function(4, GPIO_FUNC_I2C);
    gpio_set_function(5, GPIO_FUNC_I2C);
    gpio_pull_up(4); gpio_pull_up(5);
    uint8_t w[3] = { 0x10, 'x', 'y' }, p = 0x10, r[2] = { 0 };
    uint64_t t0 = time_us_64();
    int n1 = i2c_write_blocking(i2c0, 0x50, w, 3, false);
    uint64_t dt = time_us_64() - t0;
    int n2 = i2c_write_blocking(i2c0, 0x50, &p, 1, true);
    int n3 = i2c_read_blocking(i2c0, 0x50, r, 2, false);
    CHECK("i2c.eeprom", n1 == 3 && n2 == 1 && n3 == 2 && r[0] == 'x' && r[1] == 'y', "%d %d %d %02x%02x (run with --i2c 0:eeprom@0x50)", n1, n2, n3, r[0], r[1]);
    /* START + 4 x 9 bits + STOP at 400 kHz = ~95 us */
    CHECK("i2c.timing", dt >= 80 && dt <= 130, "3-byte write took %llu us", (unsigned long long)dt);
    int nack = i2c_write_blocking(i2c0, 0x51, w, 1, false);
    CHECK("i2c.addr_nack", nack == PICO_ERROR_GENERIC, "ret=%d", nack);
}

/* ---------------------------------------------------------------- PWM */
static void test_pwm_counter(void)
{
    /* slice 1 counts rising edges on its B pin (GPIO3); drive the pad with OUTOVER */
    gpio_set_function(3, GPIO_FUNC_PWM);
    gpio_set_oeover(3, GPIO_OVERRIDE_HIGH);
    gpio_set_outover(3, GPIO_OVERRIDE_LOW);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv_mode(&c, PWM_DIV_B_RISING);
    pwm_init(1, &c, true);
    for (int i = 0; i < 10; i++) {
        busy_wait_us(1); gpio_set_outover(3, GPIO_OVERRIDE_HIGH);
        busy_wait_us(1); gpio_set_outover(3, GPIO_OVERRIDE_LOW);
    }
    busy_wait_us(1);
    CHECK("pwm.b_edge_count", pwm_get_counter(1) == 10, "ctr=%u", pwm_get_counter(1));
    pwm_set_enabled(1, false);
    gpio_set_oeover(3, GPIO_OVERRIDE_NORMAL);
    gpio_set_outover(3, GPIO_OVERRIDE_NORMAL);

    /* double buffering: a new TOP takes effect only at the next wrap */
    pwm_config d = pwm_get_default_config();
    pwm_config_set_wrap(&d, 999);
    pwm_init(2, &d, true);
    busy_wait_us(2);
    pwm_set_wrap(2, 9);
    uint16_t c1 = pwm_get_counter(2);
    busy_wait_us(1);
    uint16_t c2 = pwm_get_counter(2);
    CHECK("pwm.top_double_buffered", c2 > 9 && c2 > c1, "c1=%u c2=%u", c1, c2);
    pwm_set_enabled(2, false);
}

/* ---------------------------------------------------------------- interp */
static void test_interp2(void)
{
    interp_config c0 = interp_default_config(), c1 = interp_default_config();
    interp_config_set_blend(&c0, true);
    interp_set_config(interp0, 0, &c0);
    interp_set_config(interp0, 1, &c1);
    interp0->base[0] = 100; interp0->base[1] = 200;
    interp0->accum[1] = 128;
    uint32_t l1 = interp0->peek[1], l0 = interp0->peek[0];
    CHECK("interp.blend", l1 == 150 && l0 == 128, "lane1=%lu lane0=%lu", (unsigned long)l1, (unsigned long)l0);

    interp_config o = interp_default_config();
    interp_config_set_mask(&o, 0, 7);
    interp_set_config(interp0, 0, &o);
    interp0->accum[0] = 0x123;
    bool overf = interp0->ctrl[0] & SIO_INTERP0_CTRL_LANE0_OVERF0_BITS;
    interp0->accum[0] = 0x23;
    bool clean = !(interp0->ctrl[0] & SIO_INTERP0_CTRL_LANE0_OVERF_BITS);
    CHECK("interp.overf", overf && clean, "overf=%d clean=%d", overf, clean);
}

/* ---------------------------------------------------------------- DMA */
static void test_dma2(void)
{
    static const uint8_t msg[9] = "123456789";
    uint8_t sink;
    int ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_sniff_enable(&c, true);
    dma_sniffer_enable(ch, DMA_SNIFF_CTRL_CALC_VALUE_CRC32R, true);
    dma_sniffer_set_data_accumulator(0xffffffffu);
    dma_sniffer_set_output_reverse_enabled(true);
    dma_sniffer_set_output_invert_enabled(true);
    dma_channel_configure(ch, &c, &sink, msg, 9, true);
    dma_channel_wait_for_finish_blocking(ch);
    uint32_t crc = dma_sniffer_get_data_accumulator();
    CHECK("dma.sniff_crc32", crc == 0xcbf43926u, "crc=%08lx", (unsigned long)crc);
    dma_sniffer_set_output_reverse_enabled(false);
    dma_sniffer_set_output_invert_enabled(false);
    dma_sniffer_disable();

    /* pacing timer: one word per microsecond at 125 MHz (X/Y = 1/125) */
    static uint32_t src[100], dst[100];
    for (int i = 0; i < 100; i++) src[i] = i * 3;
    dma_timer_set_fraction(0, 1, 125);
    dma_channel_config p = dma_channel_get_default_config(ch);
    channel_config_set_read_increment(&p, true);
    channel_config_set_write_increment(&p, true);
    channel_config_set_dreq(&p, dma_get_timer_dreq(0));
    uint64_t t0 = time_us_64();
    dma_channel_configure(ch, &p, dst, src, 100, true);
    dma_channel_wait_for_finish_blocking(ch);
    uint64_t dt = time_us_64() - t0;
    CHECK("dma.pacing_timer", !memcmp(src, dst, sizeof src) && dt >= 98 && dt <= 103, "100 words in %llu us",
          (unsigned long long)dt);

    /* XIP streaming: DMA pulls flash words from the stream FIFO */
    static uint32_t fl[16];
    xip_ctrl_hw->stream_ctr = 0;
    dma_channel_config s = dma_channel_get_default_config(ch);
    channel_config_set_read_increment(&s, false);
    channel_config_set_write_increment(&s, true);
    channel_config_set_dreq(&s, DREQ_XIP_STREAM);
    dma_channel_configure(ch, &s, fl, (const void *)XIP_AUX_BASE, 16, true);
    xip_ctrl_hw->stream_addr = XIP_BASE + 0x100;
    xip_ctrl_hw->stream_ctr = 16;
    dma_channel_wait_for_finish_blocking(ch);
    CHECK("xip.stream", !memcmp(fl, (const void *)(XIP_NOCACHE_NOALLOC_BASE + 0x100), sizeof fl), "mismatch");
    dma_channel_unclaim(ch);
}

/* ---------------------------------------------------------------- misc */
static volatile int nmi_hits;
static void nmi_handler(void) { hw_clear_bits(&timer_hw->intf, 1u); nmi_hits++; }

static void __not_in_flash_func(test_misc)(void)
{
    /* divider: results appear 8 cycles after the operands are written */
    sio_hw->div_udividend = 1000;
    sio_hw->div_udivisor = 7;
    uint32_t early = sio_hw->div_csr;
    __asm volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop");
    uint32_t late = sio_hw->div_csr;
    uint32_t q = sio_hw->div_quotient;
    CHECK("sio.divider_ready", !(early & 1) && (late & 1) && q == 142, "early=%lx late=%lx q=%lu",
          (unsigned long)early, (unsigned long)late, (unsigned long)q);

    /* NMI: route TIMER_IRQ_0 through SYSCFG and force it */
    exception_set_exclusive_handler(NMI_EXCEPTION, nmi_handler);
    syscfg_hw->proc0_nmi_mask = 1u << TIMER_IRQ_0;
    hw_set_bits(&timer_hw->inte, 1u);
    hw_set_bits(&timer_hw->intf, 1u);
    busy_wait_us(5);
    syscfg_hw->proc0_nmi_mask = 0;
    hw_clear_bits(&timer_hw->inte, 1u);
    CHECK("nmi.syscfg_mask", nmi_hits == 1, "hits=%d", nmi_hits);

    /* IRQOVER: force the interrupt input of GPIO6 high */
    gpio_init(6); gpio_pull_down(6);
    gpio_acknowledge_irq(6, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
    gpio_set_irqover(6, GPIO_OVERRIDE_HIGH);
    busy_wait_us(1);
    uint32_t ev = (iobank0_hw->intr[0] >> 24) & 0xf;
    gpio_set_irqover(6, GPIO_OVERRIDE_NORMAL);
    uint32_t st = iobank0_hw->io[6].status;
    CHECK("gpio.irqover", ev == 0xa && !(st & (1u << 26)), "events=%lx status=%08lx", (unsigned long)ev, (unsigned long)st);
}

int main(void)
{
    stdio_init_all();
    test_uart();
    test_adc();
    test_spi();
    test_i2c();
    test_pwm_counter();
    test_interp2();
    test_dma2();
    test_misc();
    test_rtc();
    printf("PERIPH DONE pass=%d fail=%d\n", passes, fails);
    for (;;) tight_loop_contents();
}
