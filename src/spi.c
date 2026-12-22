/*
 * spi.c - ARM PrimeCell PL022 SSP x2 (DS 4.4, PL022 TRM r1p4), master mode.
 *
 * Frames are clocked out on the real pins: SCK toggles every half bit
 * (bit time = CPSDVSR * (1 + SCR) clk_peri cycles), TX changes and RX is
 * sampled on the edges given by SPO/SPH (Motorola) or the TI synchronous
 * serial format.  CSn (SSPFSSOUT) pulses high between frames when SPH = 0,
 * as on the PL022.  RX comes from, in order: loopback (CR1.LBM), an attached
 * device model whose chip-select GPIO is low, or the routed SPIn_RX pin.
 *
 * Attachable device: a 64 KiB 25xx-style serial EEPROM (16-bit address,
 * commands 03 READ, 02 WRITE, 06 WREN, 04 WRDI, 05 RDSR, 01 WRSR) selected
 * by any GPIO, so firmware may use a SIO pin as chip select.
 */
#include "rp2040.h"
#include <string.h>

#define CR1_LBM (1u << 0)
#define CR1_SSE (1u << 1)
#define CR1_MS  (1u << 2)

#define RIS_ROR (1u << 0)
#define RIS_RT  (1u << 1)
#define RIS_RX  (1u << 2)
#define RIS_TX  (1u << 3)

enum { ROLE_RX, ROLE_CSN, ROLE_SCK, ROLE_TX };

static int pin_spi(int p) { return (p >> 3) & 1; }

static int routed_pin(rp2040_t *sys, int idx, int role)
{
    for (int p = role; p < NUM_GPIO; p += 4)
        if ((sys->gpio.ctrl[p] & 0x1f) == 1 && pin_spi(p) == idx) return p;
    return -1;
}

static int frame_bits(const spi_t *s) { int n = (int)(s->cr0 & 0xf) + 1; return n < 4 ? 4 : n; }
static int frf(const spi_t *s) { return (int)((s->cr0 >> 4) & 3); }
static int spo(const spi_t *s) { return frf(s) == 0 ? (int)((s->cr0 >> 6) & 1) : 0; }
static int sph(const spi_t *s) { return frf(s) == 0 ? (int)((s->cr0 >> 7) & 1) : 1; }

static uint64_t half_ps(rp2040_t *sys, const spi_t *s)
{
    uint32_t cp = s->cpsr & 0xfe, scr = (s->cr0 >> 8) & 0xff;
    if (!cp || !sys->peri_hz) return 0;
    return (uint64_t)cp * (1 + scr) * 1000000000000ull / sys->peri_hz / 2;
}

void spi_reset(rp2040_t *sys, int idx)
{
    spi_t *s = &sys->spi[idx];
    spi_dev_t dev = s->dev;                        /* attached hardware stays */
    memset(s, 0, sizeof *s);
    s->dev = dev;
    s->dev.selected = false;
    s->csn = 1;
    sys->gpio_dirty = true;
    sys->irq_dirty = true;
}

/* ---------------- attached 25xx serial EEPROM ---------------------------- */
void spi_attach_mem(rp2040_t *sys, int idx, int cs_pin)
{
    spi_dev_t *d = &sys->spi[idx].dev;
    d->type = 1;
    d->cs_pin = cs_pin;
    memset(d->mem, 0xff, sizeof d->mem);
}

static void dev_select(spi_dev_t *d, bool sel)
{
    if (sel == d->selected) return;
    d->selected = sel;
    d->pos = 0;
}

static uint8_t dev_out(spi_dev_t *d)
{
    if (d->pos >= 3 && d->cmd == 0x03) return d->mem[d->addr & 0xffff];
    if (d->pos >= 1 && d->cmd == 0x05) return (uint8_t)(d->st | (d->wel ? 2 : 0));
    return 0xff;
}

static void dev_in(spi_dev_t *d, uint8_t b)
{
    if (d->pos == 0) {
        d->cmd = b;
        if (b == 0x06) d->wel = 1;
        if (b == 0x04) d->wel = 0;
    } else if (d->cmd == 0x03 || d->cmd == 0x02) {
        if (d->pos == 1) d->addr = (uint32_t)b << 8;
        else if (d->pos == 2) d->addr |= b;
        else if (d->cmd == 0x03) d->addr = (d->addr + 1) & 0xffff;
        else if (d->wel) {                         /* page write, 128-byte wrap */
            d->mem[d->addr & 0xffff] = b;
            d->addr = (d->addr & ~0x7fu) | ((d->addr + 1) & 0x7f);
        }
    } else if (d->cmd == 0x01 && d->pos == 1 && d->wel) d->st = b & 0x8c;
    d->pos++;
    if (d->pos > 3 && d->cmd == 0x02 && !d->wel) d->pos = 3;
}

static void dev_deselected(spi_dev_t *d)
{
    if (d->cmd == 0x02 || d->cmd == 0x01) d->wel = 0;   /* write latch resets after a write */
    d->cmd = 0;
}

static void update_dev_select(rp2040_t *sys, spi_t *s)
{
    spi_dev_t *d = &s->dev;
    if (!d->type) return;
    bool sel = !((sys->gpio.level >> d->cs_pin) & 1);
    if (d->selected && !sel) dev_deselected(d);
    dev_select(d, sel);
}

/* ---------------- interrupts / DMA -------------------------------------- */
static void update_ris(rp2040_t *sys, spi_t *s)
{
    s->ris &= RIS_ROR | RIS_RT;
    if (s->rx_cnt >= 4) s->ris |= RIS_RX;
    if (s->tx_cnt <= 4) s->ris |= RIS_TX;
    if (!s->rx_cnt) s->ris &= ~RIS_RT;
    sys->irq_dirty = true;
}

bool spi_irq(rp2040_t *sys, int idx)
{
    spi_t *s = &sys->spi[idx];
    uint32_t ris = s->ris & ~(RIS_RX | RIS_TX);
    if (s->rx_cnt >= 4) ris |= RIS_RX;
    if (s->tx_cnt <= 4) ris |= RIS_TX;
    return (ris & s->imsc) != 0;
}

bool spi_dreq(rp2040_t *sys, int idx, bool rx)
{
    spi_t *s = &sys->spi[idx];
    if (rx) return (s->dmacr & 1) && s->rx_cnt > 0;
    return (s->dmacr & 2) && s->tx_cnt < 8;
}

/* ---------------- pins -------------------------------------------------- */
uint8_t spi_pin_out(rp2040_t *sys, int pin, uint32_t *oe)
{
    spi_t *s = &sys->spi[pin_spi(pin)];
    bool master = !(s->cr1 & CR1_MS);
    switch (pin & 3) {
    case ROLE_SCK: *oe = master; return s->sck;
    case ROLE_TX:  *oe = master || !(s->cr1 & 8); return s->mosi;
    case ROLE_CSN: *oe = master; return s->csn;
    default: *oe = 0; return 0;
    }
}

static void set_pins(rp2040_t *sys, spi_t *s, uint8_t sck, uint8_t mosi, uint8_t csn)
{
    if (s->sck != sck || s->mosi != mosi || s->csn != csn) {
        s->sck = sck; s->mosi = mosi; s->csn = csn;
        sys->gpio_dirty = true;
    }
}

static uint8_t miso_pin(rp2040_t *sys, int idx)
{
    int p = routed_pin(sys, idx, ROLE_RX);
    return p >= 0 ? (uint8_t)((sys->gpio.in >> p) & 1) : 0;
}

/* ---------------- frame engine ------------------------------------------ */
static void start_frame(rp2040_t *sys, spi_t *s, uint64_t hp)
{
    int n = frame_bits(s);
    s->tx_sh = s->txf[s->tx_rd];
    s->tx_rd = (s->tx_rd + 1) & 7; s->tx_cnt--;
    s->rx_sh = 0;
    s->busy = true;
    s->half = 0;
    update_dev_select(sys, s);
    s->bits = (s->dev.type && s->dev.selected) ? dev_out(&s->dev) : 0;   /* device reply */
    uint8_t first = (uint8_t)((s->tx_sh >> (n - 1)) & 1);
    if (frf(s) == 1) {                                   /* TI: 1-bit FSS pulse first */
        set_pins(sys, s, 0, s->mosi, 1);
        s->half = -2;
    } else set_pins(sys, s, (uint8_t)spo(s), sph(s) ? s->mosi : first, 0);
    s->next_ps = sys->time_ps + hp;
    update_ris(sys, s);
}

static void end_frame(rp2040_t *sys, spi_t *s)
{
    int n = frame_bits(s);
    if (s->rx_cnt < 8) {
        s->rxf[(s->rx_rd + s->rx_cnt) & 7] = s->rx_sh & ((1u << n) - 1);
        s->rx_cnt++;
    } else s->ris |= RIS_ROR;                            /* overrun: frame lost */
    if (s->dev.type && s->dev.selected && n == 8) dev_in(&s->dev, (uint8_t)s->tx_sh);
    s->last_rx_ps = sys->time_ps;
    s->busy = false;
    update_ris(sys, s);
}

static void edge(rp2040_t *sys, int idx, spi_t *s, uint64_t hp)
{
    int n = frame_bits(s);
    s->half++;
    if (s->half <= 0) {                                  /* TI frame pulse */
        if (s->half == 0) set_pins(sys, s, 0, s->mosi, 0);
        else set_pins(sys, s, 1, s->mosi, 1);
        s->next_ps += hp;
        return;
    }
    int k = (s->half - 1) / 2;                           /* bit index from MSB */
    bool leading = (s->half & 1) != 0;
    uint8_t sck = leading ? (uint8_t)!spo(s) : (uint8_t)spo(s);
    uint8_t mosi = s->mosi;
    bool sample, shift;
    if (frf(s) == 1) { sample = !leading; shift = leading; }       /* TI: out on rising, in on falling */
    else if (!sph(s)) { sample = leading; shift = !leading && k + 1 < n; }
    else { sample = !leading; shift = leading; }
    if (shift) {
        int b = sph(s) || frf(s) == 1 ? k : k + 1;
        mosi = (uint8_t)((s->tx_sh >> (n - 1 - b)) & 1);
    }
    set_pins(sys, s, sck, mosi, s->csn);
    if (sample) {
        uint8_t in;
        if (s->cr1 & CR1_LBM) in = s->mosi;
        else if (s->dev.type && s->dev.selected) in = (uint8_t)((s->bits >> (n - 1 - k)) & 1);
        else in = miso_pin(sys, idx);
        s->rx_sh = (uint16_t)((s->rx_sh << 1) | in);
    }
    s->next_ps += hp;
    if (s->half == 2 * n) {
        end_frame(sys, s);
        /* SPH=0 Motorola: CSn pulses high for one bit time between frames */
        if (frf(s) == 0 && !sph(s) && s->tx_cnt) { set_pins(sys, s, s->sck, s->mosi, 1); s->next_ps += 2 * hp; }
        else if (!s->tx_cnt && frf(s) != 1) set_pins(sys, s, s->sck, s->mosi, 1);
    }
}

void spi_step(rp2040_t *sys, int idx)
{
    spi_t *s = &sys->spi[idx];
    if (!(s->cr1 & CR1_SSE) || (s->cr1 & CR1_MS)) return;
    uint64_t hp = half_ps(sys, s);
    if (!hp) return;
    if (s->dev.type) update_dev_select(sys, s);
    if (s->busy) {
        if (sys->time_ps >= s->next_ps) edge(sys, idx, s, hp);
    } else if (s->tx_cnt && sys->time_ps >= s->next_ps) {
        start_frame(sys, s, hp);
    } else if (s->rx_cnt && !(s->ris & RIS_RT) && sys->time_ps - s->last_rx_ps >= 64 * hp) {
        s->ris |= RIS_RT;                                /* 32 bit-period RX timeout */
        sys->irq_dirty = true;
    }
}

/* 0 if spi_step() would act on the next cycle, else the earliest time at
   which it can act (UINT64_MAX: never without a register access). */
uint64_t spi_quiet_until(rp2040_t *sys)
{
    uint64_t d = UINT64_MAX;
    for (int i = 0; i < 2; i++) {
        spi_t *s = &sys->spi[i];
        if (!(s->cr1 & CR1_SSE) || (s->cr1 & CR1_MS)) continue;
        uint64_t hp = half_ps(sys, s);
        if (!hp) continue;
        if (s->dev.type && s->dev.selected != !((sys->gpio.level >> s->dev.cs_pin) & 1)) return 0;
        uint64_t t = UINT64_MAX;
        if (s->busy || s->tx_cnt) t = s->next_ps;
        else if (s->rx_cnt && !(s->ris & RIS_RT)) t = s->last_rx_ps + 64 * hp;
        if (t < d) d = t;
    }
    return d;
}

bool spi_idle(rp2040_t *sys)
{
    for (int i = 0; i < 2; i++) {
        spi_t *s = &sys->spi[i];
        if (!(s->cr1 & CR1_SSE)) continue;
        if (s->busy || s->tx_cnt || (s->rx_cnt && !(s->ris & RIS_RT))) return false;
    }
    return true;
}

/* ---------------- registers --------------------------------------------- */
uint32_t spi_read(rp2040_t *sys, int idx, uint32_t off)
{
    spi_t *s = &sys->spi[idx];
    switch (off) {
    case 0x00: return s->cr0;
    case 0x04: return s->cr1;
    case 0x08: {
        if (!s->rx_cnt) return 0;
        uint16_t v = s->rxf[s->rx_rd];
        s->rx_rd = (s->rx_rd + 1) & 7; s->rx_cnt--;
        update_ris(sys, s);
        return v;
    }
    case 0x0c: return (s->tx_cnt == 0 ? 1u : 0) | (s->tx_cnt < 8 ? 2u : 0) |
                      (s->rx_cnt ? 4u : 0) | (s->rx_cnt == 8 ? 8u : 0) |
                      ((s->busy || s->tx_cnt) ? 16u : 0);
    case 0x10: return s->cpsr;
    case 0x14: return s->imsc;
    case 0x18: { uint32_t r = s->ris & 3; if (s->rx_cnt >= 4) r |= RIS_RX; if (s->tx_cnt <= 4) r |= RIS_TX; return r; }
    case 0x1c: { uint32_t r = s->ris & 3; if (s->rx_cnt >= 4) r |= RIS_RX; if (s->tx_cnt <= 4) r |= RIS_TX; return r & s->imsc; }
    case 0x24: return s->dmacr;
    case 0xfe0: return 0x22;
    case 0xfe4: return 0x10;
    case 0xfe8: return 0x34;
    case 0xfec: return 0x00;
    case 0xff0: return 0x0d;
    case 0xff4: return 0xf0;
    case 0xff8: return 0x05;
    case 0xffc: return 0xb1;
    default: return 0;
    }
}

void spi_write(rp2040_t *sys, int idx, uint32_t off, uint32_t v)
{
    spi_t *s = &sys->spi[idx];
    switch (off) {
    case 0x00:
        s->cr0 = v & 0xffff;
        if (!s->busy) set_pins(sys, s, (uint8_t)spo(s), s->mosi, frf(s) == 1 ? 0 : 1);
        break;
    case 0x04:
        if (!(s->cr1 & CR1_SSE) && (v & CR1_SSE)) s->next_ps = sys->time_ps;
        s->cr1 = v & 0xf;
        sys->gpio_dirty = true;
        break;
    case 0x08:
        if (s->tx_cnt < 8) {
            s->txf[(s->tx_rd + s->tx_cnt) & 7] = (uint16_t)v;
            s->tx_cnt++;
            if (!s->busy && s->next_ps < sys->time_ps) s->next_ps = sys->time_ps;
        }
        break;
    case 0x10: s->cpsr = v & 0xfe; break;
    case 0x14: s->imsc = v & 0xf; break;
    case 0x20: s->ris &= ~(v & 3); break;
    case 0x24: s->dmacr = v & 3; break;
    default: break;
    }
    update_ris(sys, s);
}
