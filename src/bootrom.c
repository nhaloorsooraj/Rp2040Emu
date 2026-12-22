/*
 * bootrom.c - High-level-emulated (HLE) boot ROM.
 *
 * The real RP2040 boot ROM is replaced by a 16 KB image built at start-up
 * that has the same public layout (DS 2.8.3): magic, version, function and
 * data lookup tables at 0x10..0x19, and the soft-float / soft-double tables.
 * Every ROM function pointer points into a trap window (HLE_BASE..HLE_END);
 * when a core fetches from that window the function is executed natively in
 * C and the core returns to LR.
 *
 * Boot behaviour (DS 2.8.1): core 0 boots the loaded image (flash image with
 * boot2 at 0x10000000 and vector table at 0x10000100, or a RAM image); core
 * 1 parks in the ROM and waits for the FIFO launch handshake.
 */
#include "rp2040.h"
#include <math.h>
#include <string.h>

enum {
    HLE_RESET, HLE_NMI, HLE_HARDFAULT, HLE_LOOKUP, HLE_CORE1_EXIT,
    HLE_POPCOUNT, HLE_REVERSE, HLE_CLZ, HLE_CTZ,
    HLE_MEMSET, HLE_MEMSET4, HLE_MEMCPY, HLE_MEMCPY44,
    HLE_RESET_USB_BOOT, HLE_DEBUG_TRAMPOLINE, HLE_DEBUG_TRAMPOLINE_END, HLE_WAIT_FOR_VECTOR,
    HLE_CONNECT_FLASH, HLE_FLASH_EXIT_XIP, HLE_FLASH_ERASE, HLE_FLASH_PROGRAM,
    HLE_FLASH_FLUSH, HLE_FLASH_ENTER_XIP,
    HLE_FLOAT0 = 32,           /* 32 soft-float entries  */
    HLE_DOUBLE0 = 64,          /* 32 soft-double entries */
    HLE_COUNT = 96
};

#define TRAP(id) (HLE_BASE + 4u * (uint32_t)(id))
#define FUNC_TABLE   0x0100u
#define DATA_TABLE   0x0200u
#define SF_TABLE     0x0400u
#define SD_TABLE     0x0500u
#define COPYRIGHT    0x0600u
#define GITREV       0x0680u

static void w16(uint8_t *rom, uint32_t a, uint16_t v) { rom[a] = (uint8_t)v; rom[a + 1] = (uint8_t)(v >> 8); }
static void w32(uint8_t *rom, uint32_t a, uint32_t v) { w16(rom, a, (uint16_t)v); w16(rom, a + 2, (uint16_t)(v >> 16)); }
#define CODE(a, b) ((uint16_t)((a) | ((b) << 8)))

void bootrom_build(rp2040_t *sys)
{
    uint8_t *rom = sys->rom;
    memset(rom, 0, ROM_SIZE);
    w32(rom, 0x00, 0x20042000u);
    w32(rom, 0x04, TRAP(HLE_RESET) | 1);
    w32(rom, 0x08, TRAP(HLE_NMI) | 1);
    w32(rom, 0x0c, TRAP(HLE_HARDFAULT) | 1);
    rom[0x10] = 'M'; rom[0x11] = 'u'; rom[0x12] = 0x01; rom[0x13] = 3;    /* version 3 = B2 */
    w16(rom, 0x14, FUNC_TABLE);
    w16(rom, 0x16, DATA_TABLE);
    w16(rom, 0x18, (uint16_t)(TRAP(HLE_LOOKUP) | 1));

    static const struct { char a, b; int id; } funcs[] = {
        { 'P', '3', HLE_POPCOUNT }, { 'R', '3', HLE_REVERSE }, { 'L', '3', HLE_CLZ },
        { 'T', '3', HLE_CTZ }, { 'M', 'S', HLE_MEMSET }, { 'S', '4', HLE_MEMSET4 },
        { 'M', 'C', HLE_MEMCPY }, { 'C', '4', HLE_MEMCPY44 }, { 'U', 'B', HLE_RESET_USB_BOOT },
        { 'D', 'T', HLE_DEBUG_TRAMPOLINE }, { 'D', 'E', HLE_DEBUG_TRAMPOLINE_END },
        { 'W', 'V', HLE_WAIT_FOR_VECTOR }, { 'I', 'F', HLE_CONNECT_FLASH },
        { 'E', 'X', HLE_FLASH_EXIT_XIP }, { 'R', 'E', HLE_FLASH_ERASE },
        { 'R', 'P', HLE_FLASH_PROGRAM }, { 'F', 'C', HLE_FLASH_FLUSH },
        { 'C', 'X', HLE_FLASH_ENTER_XIP },
    };
    uint32_t a = FUNC_TABLE;
    for (size_t i = 0; i < sizeof funcs / sizeof funcs[0]; i++, a += 4) {
        w16(rom, a, CODE(funcs[i].a, funcs[i].b));
        w16(rom, a + 2, (uint16_t)(TRAP(funcs[i].id) | 1));
    }
    w16(rom, a, 0);

    a = DATA_TABLE;
    w16(rom, a, CODE('C', 'R')); w16(rom, a + 2, COPYRIGHT); a += 4;
    w16(rom, a, CODE('G', 'R')); w16(rom, a + 2, GITREV); a += 4;
    w16(rom, a, CODE('S', 'F')); w16(rom, a + 2, SF_TABLE); a += 4;
    w16(rom, a, CODE('S', 'D')); w16(rom, a + 2, SD_TABLE); a += 4;
    w16(rom, a, 0);

    rom[SF_TABLE - 2] = 32; rom[SD_TABLE - 2] = 32;          /* table sizes in words */
    for (uint32_t i = 0; i < 32; i++) {
        w32(rom, SF_TABLE + 4 * i, TRAP(HLE_FLOAT0 + i) | 1);
        w32(rom, SD_TABLE + 4 * i, TRAP(HLE_DOUBLE0 + i) | 1);
    }
    static const char cr[] = "(C) RP2040 emulator HLE boot ROM - not Raspberry Pi code";
    memcpy(&rom[COPYRIGHT], cr, sizeof cr);
    w32(rom, GITREV, 0x7a4f2b9eu);

    /* every trap slot holds "BKPT #0xBE ; BX LR" for disassemblers */
    for (uint32_t i = 0; i < HLE_COUNT; i++) { w16(rom, TRAP(i), 0xbebe); w16(rom, TRAP(i) + 2, 0x4770); }
}

/* ---------------- boot --------------------------------------------------- */
void bootrom_boot_core(cpu_t *c)
{
    rp2040_t *sys = c->sys;
    if (c->id == 1) {
        /* core 1 drains its mailbox, then pushes a 0 to core 0 to say it is ready */
        uint32_t dummy;
        while (sio_fifo_pop(sys, 1, &dummy)) {}
        sio_fifo_push(sys, 0, 0);
        cpu_signal_event(sys);
        c->state = CPU_ROM_WAIT;
        c->rom_wait_seq = 0;
        return;
    }
    uint32_t *sc = sys->ctl.wd_scratch;
    if (sc[4] == 0xb007c0d3u && (sc[5] ^ (uint32_t)-(int32_t)0xb007c0d3u) == sc[7] && sc[7]) {
        /* watchdog_reboot() to a given PC/SP (DS 4.7.3) */
        c->vtor = 0;
        c->r[13] = c->msp = sc[6];
        c->r[14] = 0xffffffffu;
        cpu_set_pc(c, sc[7]);
        sc[4] = 0;
        c->state = CPU_RUN;
        return;
    }
    if (!sys->boot_vector_valid) {
        rp2040_stop(sys, 1, "no bootable image (the real chip would enter USB BOOTSEL mode)");
        return;
    }
    cpu_boot_from_vector(c, sys->boot_vector);
}

/* Core 1 launch protocol (DS 2.8.2): echo each word; after 0,0,1,VTOR,SP,PC launch. */
void bootrom_core1_wait_step(cpu_t *c)
{
    rp2040_t *sys = c->sys;
    if (sys->sio.fifo_cnt[1] == 0) return;
    if (sys->sio.fifo_cnt[0] >= 8) return;        /* no room for the echo yet */
    uint32_t v;
    sio_fifo_pop(sys, 1, &v);
    if (v == 0) {                                  /* drain & resync */
        uint32_t dummy;
        while (sio_fifo_pop(sys, 1, &dummy)) {}
    }
    sio_fifo_push(sys, 0, v);
    cpu_signal_event(sys);

    static const uint32_t expect[3] = { 0, 0, 1 };
    uint32_t s = c->rom_wait_seq;
    if (s < 3) {
        c->rom_wait_seq = (v == expect[s]) ? s + 1 : (v == 0 ? 1 : 0);
        return;
    }
    c->rom_wait_vals[s - 3] = v;
    c->rom_wait_seq = s + 1;
    if (c->rom_wait_seq == 6) {
        c->vtor = c->rom_wait_vals[0];
        c->psp_active = false; c->control = 0; c->ipsr = 0;
        c->r[13] = c->msp = c->rom_wait_vals[1];
        c->r[14] = TRAP(HLE_CORE1_EXIT) | 1;
        cpu_set_pc(c, c->rom_wait_vals[2]);
        c->state = CPU_RUN;
        c->rom_wait_seq = 0;
        if (sys->trace) fprintf(stderr, "[core1] launched: pc=%08x sp=%08x vtor=%08x\n",
                                c->rom_wait_vals[2], c->rom_wait_vals[1], c->rom_wait_vals[0]);
    }
}

/* ---------------- soft float / double helpers --------------------------- */
static float    f32(uint32_t u) { float f; if (((u >> 23) & 0xff) == 0) u &= 0x80000000u; memcpy(&f, &u, 4); return f; }
static uint32_t u32f(float f)   { uint32_t u; memcpy(&u, &f, 4); if (((u >> 23) & 0xff) == 0) u &= 0x80000000u; return u; }
static double   f64(uint32_t lo, uint32_t hi)
{
    uint64_t u = (uint64_t)hi << 32 | lo; double d;
    if (((u >> 52) & 0x7ff) == 0) u &= 1ull << 63;
    memcpy(&d, &u, 8); return d;
}
static uint64_t u64d(double d)
{
    uint64_t u; memcpy(&u, &d, 8);
    if (((u >> 52) & 0x7ff) == 0) u &= 1ull << 63;
    return u;
}

static int32_t sat_i32(double x)  { if (x != x) return 0; x = floor(x); return x >= 2147483647.0 ? INT32_MAX : x <= -2147483648.0 ? INT32_MIN : (int32_t)x; }
static uint32_t sat_u32(double x) { if (x != x || x <= 0) return 0; x = floor(x); return x >= 4294967295.0 ? UINT32_MAX : (uint32_t)x; }
static int64_t sat_i64(long double x)  { if (x != x) return 0; x = floorl(x); return x >= 9223372036854775807.0L ? INT64_MAX : x <= -9223372036854775808.0L ? INT64_MIN : (int64_t)x; }
static uint64_t sat_u64(long double x) { if (x != x || x <= 0) return 0; x = floorl(x); return x >= 18446744073709551615.0L ? UINT64_MAX : (uint64_t)x; }

static int cmp3(double a, double b) { return a < b ? -1 : a > b ? 1 : 0; }

static void set_cmp_flags(cpu_t *c, double a, double b)
{
    if (a != a || b != b) { c->n = 0; c->z = 0; c->c = 1; c->v = 1; return; }   /* unordered */
    c->z = a == b; c->c = a >= b; c->n = a < b; c->v = 0;
}

/* Returns approximate cycle cost. */
static int hle_float(cpu_t *c, int i)
{
    uint32_t *r = c->r;
    float a = f32(r[0]), b = f32(r[1]);
    switch (i) {
    case 0:  r[0] = u32f(a + b); return 70;
    case 1:  r[0] = u32f(a - b); return 70;
    case 2:  r[0] = u32f(a * b); return 60;
    case 3:  r[0] = u32f(a / b); return 75;
    case 4: case 21: r[0] = (uint32_t)cmp3(a, b); return 30;
    case 5:  set_cmp_flags(c, a, b); return 30;
    case 6:  r[0] = u32f(sqrtf(a)); return 90;
    case 7:  r[0] = (uint32_t)sat_i32(a); return 30;
    case 8:  r[0] = (uint32_t)sat_i32(ldexp(a, (int32_t)r[1])); return 30;
    case 9:  r[0] = sat_u32(a); return 30;
    case 10: r[0] = sat_u32(ldexp(a, (int32_t)r[1])); return 30;
    case 11: r[0] = u32f((float)(int32_t)r[0]); return 30;
    case 12: r[0] = u32f((float)ldexp((double)(int32_t)r[0], -(int32_t)r[1])); return 30;
    case 13: r[0] = u32f((float)r[0]); return 30;
    case 14: r[0] = u32f((float)ldexp((double)r[0], -(int32_t)r[1])); return 30;
    case 15: r[0] = u32f(cosf(a)); return 600;
    case 16: r[0] = u32f(sinf(a)); return 600;
    case 17: r[0] = u32f(tanf(a)); return 750;
    case 18: { float s = sinf(a), co = cosf(a); r[0] = u32f(s); r[1] = u32f(co); return 700; }
    case 19: r[0] = u32f(expf(a)); return 500;
    case 20: r[0] = u32f(logf(a)); return 500;
    case 22: r[0] = u32f(atan2f(a, b)); return 650;
    case 23: r[0] = u32f((float)(int64_t)((uint64_t)r[1] << 32 | r[0])); return 50;
    case 24: r[0] = u32f((float)ldexpl((long double)(int64_t)((uint64_t)r[1] << 32 | r[0]), -(int32_t)r[2])); return 50;
    case 25: r[0] = u32f((float)((uint64_t)r[1] << 32 | r[0])); return 50;
    case 26: r[0] = u32f((float)ldexpl((long double)((uint64_t)r[1] << 32 | r[0]), -(int32_t)r[2])); return 50;
    case 27: { int64_t v = sat_i64(a); r[0] = (uint32_t)v; r[1] = (uint32_t)((uint64_t)v >> 32); return 50; }
    case 28: { int64_t v = sat_i64(ldexpl(a, (int32_t)r[1])); r[0] = (uint32_t)v; r[1] = (uint32_t)((uint64_t)v >> 32); return 50; }
    case 29: { uint64_t v = sat_u64(a); r[0] = (uint32_t)v; r[1] = (uint32_t)(v >> 32); return 50; }
    case 30: { uint64_t v = sat_u64(ldexpl(a, (int32_t)r[1])); r[0] = (uint32_t)v; r[1] = (uint32_t)(v >> 32); return 50; }
    case 31: { uint64_t v = u64d((double)a); r[0] = (uint32_t)v; r[1] = (uint32_t)(v >> 32); return 30; }
    default: return 1;
    }
}

static int hle_double(cpu_t *c, int i)
{
    uint32_t *r = c->r;
    double a = f64(r[0], r[1]), b = f64(r[2], r[3]);
    uint64_t o;
#define RET_D(x) do { o = u64d(x); r[0] = (uint32_t)o; r[1] = (uint32_t)(o >> 32); } while (0)
    switch (i) {
    case 0:  RET_D(a + b); return 140;
    case 1:  RET_D(a - b); return 140;
    case 2:  RET_D(a * b); return 140;
    case 3:  RET_D(a / b); return 200;
    case 4: case 21: r[0] = (uint32_t)cmp3(a, b); return 40;
    case 5:  set_cmp_flags(c, a, b); return 40;
    case 6:  RET_D(sqrt(a)); return 250;
    case 7:  r[0] = (uint32_t)sat_i32(a); return 40;
    case 8:  r[0] = (uint32_t)sat_i32(ldexp(a, (int32_t)r[2])); return 40;
    case 9:  r[0] = sat_u32(a); return 40;
    case 10: r[0] = sat_u32(ldexp(a, (int32_t)r[2])); return 40;
    case 11: RET_D((double)(int32_t)r[0]); return 40;
    case 12: RET_D(ldexp((double)(int32_t)r[0], -(int32_t)r[1])); return 40;
    case 13: RET_D((double)r[0]); return 40;
    case 14: RET_D(ldexp((double)r[0], -(int32_t)r[1])); return 40;
    case 15: RET_D(cos(a)); return 1600;
    case 16: RET_D(sin(a)); return 1600;
    case 17: RET_D(tan(a)); return 1800;
    case 18: {
        uint64_t s = u64d(sin(a)), co = u64d(cos(a));
        r[0] = (uint32_t)s; r[1] = (uint32_t)(s >> 32); r[2] = (uint32_t)co; r[3] = (uint32_t)(co >> 32);
        return 2000;
    }
    case 19: RET_D(exp(a)); return 1500;
    case 20: RET_D(log(a)); return 1500;
    case 22: RET_D(atan2(a, b)); return 1800;
    case 23: RET_D((double)(int64_t)((uint64_t)r[1] << 32 | r[0])); return 60;
    case 24: RET_D((double)ldexpl((long double)(int64_t)((uint64_t)r[1] << 32 | r[0]), -(int32_t)r[2])); return 60;
    case 25: RET_D((double)((uint64_t)r[1] << 32 | r[0])); return 60;
    case 26: RET_D((double)ldexpl((long double)((uint64_t)r[1] << 32 | r[0]), -(int32_t)r[2])); return 60;
    case 27: { int64_t v = sat_i64(a); r[0] = (uint32_t)v; r[1] = (uint32_t)((uint64_t)v >> 32); return 60; }
    case 28: { int64_t v = sat_i64(ldexpl(a, (int32_t)r[2])); r[0] = (uint32_t)v; r[1] = (uint32_t)((uint64_t)v >> 32); return 60; }
    case 29: { uint64_t v = sat_u64(a); r[0] = (uint32_t)v; r[1] = (uint32_t)(v >> 32); return 60; }
    case 30: { uint64_t v = sat_u64(ldexpl(a, (int32_t)r[2])); r[0] = (uint32_t)v; r[1] = (uint32_t)(v >> 32); return 60; }
    case 31: r[0] = u32f((float)a); return 40;
    default: return 1;
    }
#undef RET_D
}

/* ---------------- flash (DS 2.8.3.1.3) ---------------------------------- */
static void flash_erase(rp2040_t *sys, uint32_t off, uint32_t count)
{
    uint32_t start = off & ~0xfffu, end = (off + count + 0xfffu) & ~0xfffu;
    if (end > sys->flash_size) end = sys->flash_size;
    if (start < end) memset(sys->flash + start, 0xff, end - start);
}

static void flash_program(rp2040_t *sys, uint32_t off, uint32_t src, uint32_t count)
{
    for (uint32_t i = 0; i < count && off + i < sys->flash_size; i++) {
        uint32_t v = 0;
        bus_read(sys, -1, src + i, 1, &v);
        sys->flash[off + i] &= (uint8_t)v;      /* NOR flash: program can only clear bits */
    }
}

/* ---------------- trap dispatcher --------------------------------------- */
bool bootrom_hle_call(cpu_t *c, uint32_t pc)
{
    rp2040_t *sys = c->sys;
    if ((pc - HLE_BASE) & 3) return false;
    int id = (int)((pc - HLE_BASE) >> 2);
    uint32_t *r = c->r;
    int cyc = 4;

    switch (id) {
    case HLE_RESET:
        cpu_reset(c);
        bootrom_boot_core(c);
        return true;
    case HLE_NMI:
        rp2040_stop(sys, 3, "core%d: NMI taken with VTOR pointing at the boot ROM", c->id);
        return true;
    case HLE_HARDFAULT:
        rp2040_stop(sys, 3, "core%d: HardFault with VTOR pointing at the boot ROM", c->id);
        return true;
    case HLE_CORE1_EXIT:
    case HLE_WAIT_FOR_VECTOR:
        c->state = CPU_ROM_WAIT; c->rom_wait_seq = 0;
        return true;
    case HLE_LOOKUP: {                                /* rom_table_lookup(table, code) */
        uint32_t t = r[0], code = r[1] & 0xffff, res = 0;
        for (int k = 0; k < 256; k++, t += 4) {
            uint32_t e = bus_peek32(sys, t);
            if ((e & 0xffff) == 0) break;
            if ((e & 0xffff) == code) { res = e >> 16; break; }
        }
        r[0] = res; cyc = 20;
        break;
    }
    case HLE_POPCOUNT: r[0] = (uint32_t)__builtin_popcount(r[0]); break;
    case HLE_REVERSE: {
        uint32_t v = r[0], o = 0;
        for (int k = 0; k < 32; k++) o |= ((v >> k) & 1) << (31 - k);
        r[0] = o; break;
    }
    case HLE_CLZ: r[0] = r[0] ? (uint32_t)__builtin_clz(r[0]) : 32; break;
    case HLE_CTZ: r[0] = r[0] ? (uint32_t)__builtin_ctz(r[0]) : 32; break;
    case HLE_MEMSET: case HLE_MEMSET4: {
        uint32_t d = r[0], v = r[1] & 0xff, n = r[2];
        for (uint32_t k = 0; k < n; k++) bus_write(sys, c->id, d + k, 1, v);
        cyc = 8 + (int)n / 4;
        break;
    }
    case HLE_MEMCPY: case HLE_MEMCPY44: {
        uint32_t d = r[0], s = r[1], n = r[2], v;
        for (uint32_t k = 0; k < n; k++) { bus_read(sys, c->id, s + k, 1, &v); bus_write(sys, c->id, d + k, 1, v); }
        cyc = 8 + (int)n / 2;
        break;
    }
    case HLE_RESET_USB_BOOT:
        rp2040_stop(sys, 0, "reset_usb_boot() called: device would enter BOOTSEL mode");
        return true;
    case HLE_DEBUG_TRAMPOLINE: case HLE_DEBUG_TRAMPOLINE_END:
        break;
    case HLE_CONNECT_FLASH: case HLE_FLASH_EXIT_XIP: case HLE_FLASH_FLUSH: case HLE_FLASH_ENTER_XIP:
        cyc = 50;
        break;
    case HLE_FLASH_ERASE:
        flash_erase(sys, r[0] & 0xffffff, r[1]);
        cyc = 2000;
        break;
    case HLE_FLASH_PROGRAM:
        flash_program(sys, r[0] & 0xffffff, r[1], r[2]);
        cyc = 200 + (int)r[2] * 8;
        break;
    default:
        if (id >= HLE_FLOAT0 && id < HLE_FLOAT0 + 32) cyc = hle_float(c, id - HLE_FLOAT0);
        else if (id >= HLE_DOUBLE0 && id < HLE_DOUBLE0 + 32) cyc = hle_double(c, id - HLE_DOUBLE0);
        else return false;
        break;
    }
    c->stall = cyc - 1;
    c->instructions++;
    cpu_return_to(c, c->r[14]);
    return true;
}
