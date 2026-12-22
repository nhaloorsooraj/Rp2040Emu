/*
 * uart.c - ARM PrimeCell PL011 UART x2 (DS 4.2, PL011 TRM r1p5).
 *
 * Bit-accurate model.  The transmitter shifts real frames (start, 5-8 data
 * bits LSB first, optional parity, 1-2 stop bits) out on every GPIO routed
 * to UARTn_TX at the programmed baud rate; the receiver samples the routed
 * UARTn_RX pin at the centre of each bit and reports framing, parity, break
 * and overrun errors.  The host terminal is a second UART on the far end of
 * the wire: bytes queued with uart_rx_push() are serialised onto the RX pin
 * with the same line settings, and frames seen on the TX pin are printed.
 *
 * Baud generator: bit time = 16 * (IBRD + FBRD/64) / clk_peri.  IBRD/FBRD
 * only take effect when LCR_H is written (PL011 behaviour, which the SDK
 * relies on).
 */
#include "rp2040.h"
#include <string.h>

#define RIS_RX  (1u << 4)
#define RIS_TX  (1u << 5)
#define RIS_RT  (1u << 6)
#define RIS_FE  (1u << 7)
#define RIS_PE  (1u << 8)
#define RIS_BE  (1u << 9)
#define RIS_OE  (1u << 10)

#define CR_UARTEN (1u << 0)
#define CR_LBE    (1u << 7)
#define CR_TXE    (1u << 8)
#define CR_RXE    (1u << 9)
#define CR_RTS    (1u << 11)
#define CR_RTSEN  (1u << 14)
#define CR_CTSEN  (1u << 15)

#define LCR_BRK  (1u << 0)
#define LCR_PEN  (1u << 1)
#define LCR_EPS  (1u << 2)
#define LCR_STP2 (1u << 3)
#define LCR_FEN  (1u << 4)
#define LCR_SPS  (1u << 7)

enum { ROLE_TX, ROLE_RX, ROLE_CTS, ROLE_RTS };

static int pin_uart(int p) { return ((p + 4) >> 3) & 1; }

/* first GPIO whose FUNCSEL routes UART `idx` signal `role` to it, or -1 */
static int routed_pin(rp2040_t *sys, int idx, int role)
{
    uart_t *u = &sys->uart[idx];
    if (u->pin_gen != sys->gpio.ctrl_gen) {
        for (int r = 0; r < 4; r++) {
            u->pin[r] = -1;
            for (int p = r; p < NUM_GPIO; p += 4)
                if ((sys->gpio.ctrl[p] & 0x1f) == 2 && pin_uart(p) == idx) { u->pin[r] = p; break; }
        }
        u->pin_gen = sys->gpio.ctrl_gen;
    }
    return u->pin[role];
}

static uint32_t depth(const uart_t *u) { return (u->lcr_h & LCR_FEN) ? 32 : 1; }

static uint64_t bit_ps(rp2040_t *sys, uart_t *u)
{
    if (u->bp_brd != u->brd || u->bp_hz != sys->peri_hz) {
        u->bp_brd = u->brd; u->bp_hz = sys->peri_hz;
        u->bp = (!u->brd || !sys->peri_hz) ? 0 : (uint64_t)u->brd * 1000000000000ull / (4ull * sys->peri_hz);
    }
    return u->bp;
}

static int parity_bit(const uart_t *u, uint32_t data)
{
    if (u->lcr_h & LCR_SPS) return (u->lcr_h & LCR_EPS) ? 0 : 1;   /* stick parity */
    int odd = __builtin_popcount(data) & 1;
    return (u->lcr_h & LCR_EPS) ? odd : !odd;
}

/* frame bits LSB first; returns the bit count */
static int make_frame(const uart_t *u, uint32_t data, uint32_t *frame)
{
    int wlen = 5 + (int)((u->lcr_h >> 5) & 3), n = 0;
    uint32_t f = 0;                                  /* start bit = 0 */
    n = 1;
    data &= (1u << wlen) - 1;
    f |= data << n; n += wlen;
    if (u->lcr_h & LCR_PEN) { f |= (uint32_t)parity_bit(u, data) << n; n++; }
    int stops = (u->lcr_h & LCR_STP2) ? 2 : 1;
    for (int i = 0; i < stops; i++) { f |= 1u << n; n++; }
    *frame = f;
    return n;
}

void uart_reset(rp2040_t *sys, int idx)
{
    uart_t *u = &sys->uart[idx];
    FILE *out = u->out;
    uint8_t q[sizeof u->host_q];
    uint32_t rd = u->host_rd, cnt = u->host_cnt;
    memcpy(q, u->host_q, sizeof q);                  /* the terminal is outside the chip */
    memset(u, 0, sizeof *u);
    memcpy(u->host_q, q, sizeof q);
    u->host_rd = rd; u->host_cnt = cnt;
    u->host_pin = -1;
    u->pin_gen = sys->gpio.ctrl_gen - 1;
    u->bp_hz = 1;
    u->index = idx;
    u->out = out;
    u->cr = 0x300;                                   /* TXE | RXE */
    u->ifls = 0x12;
    u->tx_line = 1;
    u->rx_prev = 1;
    sys->gpio_dirty = true;
}

/* ---------------- interrupts -------------------------------------------- */
static uint32_t rx_trigger(const uart_t *u)
{
    static const uint32_t lv[8] = { 4, 8, 16, 24, 28, 28, 28, 28 };
    return (u->lcr_h & LCR_FEN) ? lv[(u->ifls >> 3) & 7] : 1;
}

static uint32_t tx_trigger(const uart_t *u)
{
    static const uint32_t lv[8] = { 4, 8, 16, 24, 28, 28, 28, 28 };
    return (u->lcr_h & LCR_FEN) ? lv[u->ifls & 7] : 0;
}

/* RX level interrupt: asserted when the FIFO reaches the trigger level,
   removed when reads take it back below.  TX: asserted when the FIFO drains
   to the trigger level (edge, so an idle empty FIFO raises nothing -- the
   well-known PL011 "prime the FIFO" behaviour), removed by filling above. */
static void rx_level_changed(rp2040_t *sys, uart_t *u)
{
    if (u->rx_cnt >= rx_trigger(u)) u->ris |= RIS_RX; else u->ris &= ~RIS_RX;
    if (!u->rx_cnt) u->ris &= ~RIS_RT;
    sys->irq_dirty = true;
}

static void tx_level_changed(rp2040_t *sys, uart_t *u, uint32_t before)
{
    uint32_t t = tx_trigger(u);
    if (u->tx_cnt > t) u->ris &= ~RIS_TX;
    else if (before > t) u->ris |= RIS_TX;
    sys->irq_dirty = true;
}

bool uart_irq(rp2040_t *sys, int idx)
{
    uart_t *u = &sys->uart[idx];
    return (u->ris & u->imsc & 0x7ff) != 0;
}

bool uart_dreq(rp2040_t *sys, int idx, bool rx)
{
    uart_t *u = &sys->uart[idx];
    if (rx) return (u->dmacr & 1) && u->rx_cnt > 0;
    return (u->dmacr & 2) && u->tx_cnt < depth(u);
}

/* ---------------- pins -------------------------------------------------- */
static bool cts_asserted(rp2040_t *sys, int idx)
{
    int p = routed_pin(sys, idx, ROLE_CTS);
    return p >= 0 && !((sys->gpio.in >> p) & 1);    /* nUARTCTS active low */
}

static uint8_t nrts(rp2040_t *sys, uart_t *u)
{
    (void)sys;
    if (u->cr & CR_RTSEN) return u->rx_cnt >= depth(u) ? 1 : 0;
    return (u->cr & CR_RTS) ? 0 : 1;
}

uint8_t uart_pin_out(rp2040_t *sys, int pin, uint32_t *oe)
{
    uart_t *u = &sys->uart[pin_uart(pin)];
    switch (pin & 3) {
    case ROLE_TX:
        *oe = 1;
        if (u->lcr_h & LCR_BRK) return 0;
        return (u->cr & CR_LBE) ? 1 : u->tx_line;   /* loopback keeps the pin idle */
    case ROLE_RTS: *oe = 1; return nrts(sys, u);
    default: *oe = 0; return 0;
    }
}

static void set_tx_line(rp2040_t *sys, uart_t *u, uint8_t v)
{
    if (u->tx_line != v) { u->tx_line = v; sys->gpio_dirty = true; }
}

/* ---------------- transmitter ------------------------------------------- */
static void deliver_to_host(rp2040_t *sys, int idx, uart_t *u)
{
    u->tx_bytes++;
    if (u->cr & CR_LBE) return;
    int p = routed_pin(sys, idx, ROLE_TX);
    if (p < 0 || (sys->gpio.pads[p] & 0x80)) return;   /* not on a pin / output disabled */
    rp2040_uart_out(sys, idx, u->tx_byte);
}

static void tx_tick(rp2040_t *sys, int idx, uart_t *u, uint64_t bp)
{
    uint64_t now = sys->time_ps;
    if (u->tx_busy) {
        if (now < u->tx_next_ps) return;
        u->tx_frame >>= 1;
        if (--u->tx_bits == 0) {
            u->tx_busy = false;
            set_tx_line(sys, u, 1);
            deliver_to_host(sys, idx, u);
        } else {
            set_tx_line(sys, u, u->tx_frame & 1);
            u->tx_next_ps += bp;
            return;
        }
    }
    if (!u->tx_cnt || (u->cr & (CR_UARTEN | CR_TXE)) != (CR_UARTEN | CR_TXE)) return;
    if ((u->cr & CR_CTSEN) && !cts_asserted(sys, idx)) return;
    uint32_t before = u->tx_cnt;
    u->tx_byte = u->txf[u->tx_rd];
    u->tx_rd = (u->tx_rd + 1) & 31; u->tx_cnt--;
    tx_level_changed(sys, u, before);
    u->tx_bits = make_frame(u, u->tx_byte, &u->tx_frame);
    u->tx_busy = true;
    set_tx_line(sys, u, 0);
    u->tx_next_ps = now + bp;
}

/* ---------------- receiver ---------------------------------------------- */
static uint8_t rx_input(rp2040_t *sys, int idx, uart_t *u)
{
    if (u->cr & CR_LBE) return (u->lcr_h & LCR_BRK) ? 0 : u->tx_line;
    int p = routed_pin(sys, idx, ROLE_RX);
    if (p < 0) return 1;
    return (sys->gpio.in >> p) & 1;
}

static void rx_push(rp2040_t *sys, uart_t *u, uint16_t v)
{
    if (u->rx_cnt >= depth(u)) {                     /* overrun: character lost */
        u->rsr |= 8;
        u->ris |= RIS_OE;
        if (u->rx_cnt) u->rxf[(u->rx_rd + u->rx_cnt - 1) & 31] |= 1u << 11;
        sys->irq_dirty = true;
        return;
    }
    u->rxf[(u->rx_rd + u->rx_cnt) & 31] = v;
    u->rx_cnt++;
    if (v & (1u << 8))  u->ris |= RIS_FE;
    if (v & (1u << 9))  u->ris |= RIS_PE;
    if (v & (1u << 10)) u->ris |= RIS_BE;
    rx_level_changed(sys, u);
}

static void rx_tick(rp2040_t *sys, int idx, uart_t *u, uint64_t bp)
{
    uint8_t in = rx_input(sys, idx, u);
    uint64_t now = sys->time_ps;
    bool on = (u->cr & (CR_UARTEN | CR_RXE)) == (CR_UARTEN | CR_RXE);

    if (!u->rx_active) {
        if (on && u->rx_prev && !in) {               /* falling edge: start bit */
            u->rx_active = true;
            u->rx_bit = 0;
            u->rx_shift = 0;
            u->rx_next_ps = now + bp / 2;
        }
    } else if (now >= u->rx_next_ps) {
        int wlen = 5 + (int)((u->lcr_h >> 5) & 3);
        int pen = (u->lcr_h & LCR_PEN) ? 1 : 0;
        int b = u->rx_bit;
        if (b == 0) {
            if (in) u->rx_active = false;            /* glitch, not a start bit */
        } else {
            u->rx_shift |= (uint32_t)in << (b - 1);
        }
        if (u->rx_active && b == wlen + pen + 1) {   /* first stop bit sampled */
            uint32_t data = u->rx_shift & ((1u << wlen) - 1);
            uint16_t v = (uint16_t)data;
            if (!in) v |= 1u << 8;                                   /* FE */
            if (pen && (int)((u->rx_shift >> wlen) & 1) != parity_bit(u, data)) v |= 1u << 9;
            if (!in && (u->rx_shift & ((1u << (wlen + pen + 1)) - 1)) == 0)
                v = (uint16_t)((v & ~0x3ffu) | (1u << 10) | (1u << 8));   /* break */
            rx_push(sys, u, v);
            u->rx_last_ps = now;
            u->rx_active = false;     /* a low stop bit (FE/break) needs a rising edge first */
        } else if (u->rx_active) {
            u->rx_bit++;
            u->rx_next_ps += bp;
        }
    }
    u->rx_prev = in;

    /* receive timeout: FIFO not empty and nothing received for 32 bit times */
    if (u->rx_cnt && !(u->ris & RIS_RT) && !u->rx_active && now - u->rx_last_ps >= 32 * bp) {
        u->ris |= RIS_RT;
        sys->irq_dirty = true;
    }
}

/* ---------------- host terminal on the RX wire --------------------------- */
void uart_rx_push(rp2040_t *sys, int idx, uint8_t ch)
{
    uart_t *u = &sys->uart[idx];
    if (u->host_cnt >= sizeof u->host_q) return;
    u->host_q[(u->host_rd + u->host_cnt) % sizeof u->host_q] = ch;
    u->host_cnt++;
}

static void host_tick(rp2040_t *sys, int idx, uart_t *u, uint64_t bp)
{
    uint64_t now = sys->time_ps;
    if (u->host_busy) {
        if (now < u->host_next_ps) return;
        u->host_frame >>= 1;
        if (--u->host_bits == 0) { u->host_busy = false; gpio_drive(sys, u->host_pin, 1); }
        else { gpio_drive(sys, u->host_pin, (int)(u->host_frame & 1)); u->host_next_ps += bp; return; }
    }
    if (!u->host_cnt) return;
    /* the terminal waits until the firmware has opened the port */
    if ((u->cr & (CR_UARTEN | CR_RXE)) != (CR_UARTEN | CR_RXE) || (u->cr & CR_LBE)) return;
    int p = routed_pin(sys, idx, ROLE_RX);
    if (p < 0) return;
    if (u->host_pin != p) {                          /* connect: idle high for one frame */
        if (u->host_pin >= 0) gpio_drive(sys, u->host_pin, -1);
        u->host_pin = p;
        gpio_drive(sys, p, 1);
        u->host_next_ps = now + 12 * bp;
        u->host_busy = true; u->host_bits = 1; u->host_frame = 1;
        return;
    }
    uint8_t ch = u->host_q[u->host_rd];
    u->host_rd = (u->host_rd + 1) % sizeof u->host_q; u->host_cnt--;
    u->host_bits = make_frame(u, ch, &u->host_frame);
    u->host_busy = true;
    gpio_drive(sys, p, 0);
    u->host_next_ps = now + bp;
}

void uart_step(rp2040_t *sys, int idx)
{
    uart_t *u = &sys->uart[idx];
    uint64_t bp = bit_ps(sys, u);
    u->last_in = sys->gpio.in;
    if (!bp) return;
    tx_tick(sys, idx, u, bp);
    host_tick(sys, idx, u, bp);
    rx_tick(sys, idx, u, bp);
}

/* For one UART whose uart_step() gate in periph_step() is open: 0 if
   uart_step() would change anything on the next cycle, else the earliest
   time at which it can (each sub-step is a pure time comparison until
   then, given that the pins do not change). */
uint64_t uart_quiet_until(rp2040_t *sys, int idx)
{
    uart_t *u = &sys->uart[idx];
    if (sys->gpio.in != u->last_in) return 0;
    uint64_t bp = bit_ps(sys, u);
    if (!bp) return UINT64_MAX;
    uint64_t d = UINT64_MAX;
    /* transmitter */
    if (u->tx_busy) d = u->tx_next_ps;
    else if (u->tx_cnt && (u->cr & (CR_UARTEN | CR_TXE)) == (CR_UARTEN | CR_TXE) &&
             !((u->cr & CR_CTSEN) && !cts_asserted(sys, idx))) return 0;
    /* simulated terminal */
    if (u->host_busy) { if (u->host_next_ps < d) d = u->host_next_ps; }
    else if (u->host_cnt && (u->cr & (CR_UARTEN | CR_RXE)) == (CR_UARTEN | CR_RXE) && !(u->cr & CR_LBE) &&
             routed_pin(sys, idx, ROLE_RX) >= 0) return 0;
    /* receiver */
    uint8_t in = rx_input(sys, idx, u);
    bool on = (u->cr & (CR_UARTEN | CR_RXE)) == (CR_UARTEN | CR_RXE);
    if (u->rx_prev != in) return 0;
    if (!u->rx_active) { if (on && u->rx_prev && !in) return 0; }
    else if (u->rx_next_ps < d) d = u->rx_next_ps;
    if (u->rx_cnt && !(u->ris & RIS_RT) && !u->rx_active && u->rx_last_ps + 32 * bp < d) d = u->rx_last_ps + 32 * bp;
    return d;
}

/* true when no UART event can happen without CPU/DMA action */
bool uart_idle(rp2040_t *sys)
{
    for (int i = 0; i < 2; i++) {
        uart_t *u = &sys->uart[i];
        if (!(u->cr & CR_UARTEN)) continue;
        if (u->tx_busy || u->rx_active || u->host_busy) return false;
        if (u->tx_cnt && (u->cr & CR_TXE)) return false;
        if (u->host_cnt && routed_pin(sys, i, ROLE_RX) >= 0) return false;
        if (u->rx_cnt && !(u->ris & RIS_RT)) return false;
    }
    return true;
}

/* ---------------- registers --------------------------------------------- */
uint32_t uart_read(rp2040_t *sys, int idx, uint32_t off)
{
    uart_t *u = &sys->uart[idx];
    switch (off) {
    case 0x00: {                                     /* UARTDR */
        if (!u->rx_cnt) return 0;
        uint16_t v = u->rxf[u->rx_rd];
        u->rx_rd = (u->rx_rd + 1) & 31; u->rx_cnt--;
        u->rsr = (u->rsr & 8) | ((v >> 8) & 7);
        if (v & (1u << 11)) u->rsr |= 8;
        rx_level_changed(sys, u);
        sys->gpio_dirty = true;                      /* nRTS may change */
        return v & 0xfff;
    }
    case 0x04: return u->rsr & 0xf;
    case 0x18: {                                     /* UARTFR */
        uint32_t fr = 0;
        if (cts_asserted(sys, idx)) fr |= 1u << 0;
        if (u->tx_busy || u->tx_cnt) fr |= 1u << 3;  /* BUSY */
        if (!u->rx_cnt) fr |= 1u << 4;               /* RXFE */
        if (u->tx_cnt >= depth(u)) fr |= 1u << 5;    /* TXFF */
        if (u->rx_cnt >= depth(u)) fr |= 1u << 6;    /* RXFF */
        if (!u->tx_cnt) fr |= 1u << 7;               /* TXFE */
        return fr;
    }
    case 0x20: return 0;                             /* UARTILPR (IrDA unused) */
    case 0x24: return u->ibrd;
    case 0x28: return u->fbrd;
    case 0x2c: return u->lcr_h;
    case 0x30: return u->cr;
    case 0x34: return u->ifls;
    case 0x38: return u->imsc;
    case 0x3c: return u->ris;
    case 0x40: return u->ris & u->imsc;
    case 0x48: return u->dmacr;
    case 0xfe0: return 0x11;                         /* UARTPeriphID0..3 */
    case 0xfe4: return 0x10;
    case 0xfe8: return 0x34;
    case 0xfec: return 0x00;
    case 0xff0: return 0x0d;                         /* UARTPCellID0..3 */
    case 0xff4: return 0xf0;
    case 0xff8: return 0x05;
    case 0xffc: return 0xb1;
    default: return 0;
    }
}

void uart_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v)
{
    uart_t *u = &sys->uart[idx];
    switch (off) {
    case 0x00:
        if (u->tx_cnt < depth(u)) {
            u->txf[(u->tx_rd + u->tx_cnt) & 31] = (uint8_t)v;
            u->tx_cnt++;
            tx_level_changed(sys, u, u->tx_cnt - 1);
        }
        break;
    case 0x04: u->rsr = 0; break;                    /* any write clears errors */
    case 0x24: u->ibrd = v & 0xffff; break;
    case 0x28: u->fbrd = v & 0x3f; break;
    case 0x2c:
        u->lcr_h = v & 0xff;
        u->brd = 64 * u->ibrd + u->fbrd;             /* divisor latched here */
        sys->gpio_dirty = true;
        rx_level_changed(sys, u);
        break;
    case 0x30: u->cr = v & 0xff87; sys->gpio_dirty = true; break;
    case 0x34: u->ifls = v & 0x3f; break;
    case 0x38: u->imsc = v & 0x7ff; break;
    case 0x44: u->ris &= ~(v & 0x7ff); break;        /* UARTICR */
    case 0x48: u->dmacr = v & 7; break;
    default: break;
    }
    sys->irq_dirty = true;
}
