#define _POSIX_C_SOURCE 200809L
/*
 * main.c - command-line front end for the RP2040 emulator.
 */
#include "rp2040.h"
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef _WIN32
#include <conio.h>
#include <io.h>
#include <windows.h>
#define isatty _isatty
#define fileno _fileno
#else
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#endif

static void usage(void)
{
    fprintf(stderr,
        "rp2040emu - Raspberry Pi RP2040 / Pico emulator\n"
        "\n"
        "usage: rp2040emu [options] <firmware.uf2 | firmware.elf | firmware.bin>\n"
        "\n"
        "  -t, --time <sec>        stop after <sec> seconds of emulated time\n"
        "  -c, --cycles <n>        stop after <n> clk_sys cycles\n"
        "  -r, --realtime          throttle to real time (for interactive use)\n"
        "  -i, --interactive       forward keyboard input to the USB CDC port once it is\n"
        "                          configured, otherwise to UART0 RX\n"
        "      --uart-in <text>    queue <text> into UART0 RX (\\n and \\r escapes)\n"
        "      --usb-in <text>     queue <text> for the USB CDC bulk OUT endpoint\n"
        "      --adc <n>=<volts>   set the voltage on ADC input n (0-3 = GPIO26-29)\n"
        "      --temp <celsius>    die temperature seen by ADC input 4 (default 27)\n"
        "      --i2c <b>:<type>@<addr>  attach an I2C target to I2C<b>: type eeprom (24C02)\n"
        "                          or regs (256-byte register file), e.g. 0:eeprom@0x50\n"
        "      --spi-mem <b>:<cs>  attach a 64 KiB 25xx serial EEPROM to SPI<b>, selected\n"
        "                          by GPIO <cs> low\n"
        "      --gpio <pin>=<0|1>  drive an input pin from outside (repeatable)\n"
        "      --vcd <file>        record GPIO levels to a VCD waveform file\n"
        "      --vcd-pins <mask>   pins to record (hex mask, default 0x3fffffff)\n"
        "      --flash-size <n>    flash size in bytes (default 2097152)\n"
        "      --flash-file <f>    load flash contents from <f> and save them back on exit\n"
        "      --exit-on <text>    stop with status 0 when UART output contains <text>\n"
        "      --no-reboot         stop instead of rebooting on watchdog / SYSRESETREQ\n"
        "      --trace             log faults, breakpoints and core launches to stderr\n"
        "      --stats             print cycle / instruction statistics at exit\n"
        "      --lockstep          step every block on every cycle (reference mode,\n"
        "                          slower; results are identical to the default)\n"
        "      --exec-hash         with --stats, hash the cycle and address of every\n"
        "                          executed instruction (for --lockstep comparisons)\n"
        "  -h, --help              this help\n");
}

/* ---------------- host keyboard --------------------------------------- */
#ifndef _WIN32
static struct termios saved_tio;
static bool tio_saved;
static void tty_restore(void) { if (tio_saved) tcsetattr(0, TCSANOW, &saved_tio); }
static void tty_raw(void)
{
    if (!isatty(0) || tcgetattr(0, &saved_tio)) return;
    tio_saved = true;
    struct termios t = saved_tio;
    t.c_lflag &= ~(tcflag_t)(ICANON | ECHO);
    tcsetattr(0, TCSANOW, &t);
    atexit(tty_restore);
}
static int key_poll(void)
{
    fd_set s; struct timeval tv = { 0, 0 };
    FD_ZERO(&s); FD_SET(0, &s);
    if (select(1, &s, NULL, NULL, &tv) > 0) { unsigned char ch; if (read(0, &ch, 1) == 1) return ch; }
    return -1;
}
static void sleep_us(long us) { struct timespec ts = { us / 1000000, (us % 1000000) * 1000 }; nanosleep(&ts, NULL); }
#else
static void tty_raw(void) {}
static int key_poll(void) { return _kbhit() ? _getch() : -1; }
static void sleep_us(long us)
{
    static int init;
    if (!init) {   /* 1 ms scheduler tick (default is 15.6 ms); winmm loaded at run time */
        HMODULE m = LoadLibraryA("winmm.dll");
        FARPROC f = m ? GetProcAddress(m, "timeBeginPeriod") : NULL;
        if (f) ((UINT (WINAPI *)(UINT))(void *)f)(1);
        init = 1;
    }
    Sleep((DWORD)(us / 1000));
}
#endif

static double wall_seconds(void)
{
#ifdef _WIN32
    LARGE_INTEGER f, c;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart / (double)f.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec / 1e9;
#endif
}

static void queue_text(rp2040_t *sys, const char *s, bool usb)
{
    for (; *s; s++) {
        char c = *s;
        if (c == '\\' && s[1] == 'n') { c = '\n'; s++; }
        else if (c == '\\' && s[1] == 'r') { c = '\r'; s++; }
        if (usb) usb_host_send(sys, (uint8_t)c); else uart_rx_push(sys, 0, (uint8_t)c);
    }
}

/* FNV-1a over SRAM, USB DPRAM, core registers and the timer: two runs that
   end in the same machine state print the same value. */
static uint64_t state_hash(rp2040_t *sys)
{
    uint64_t h = 1469598103934665603ull;
#define MIX(p, n) for (size_t k_ = 0; k_ < (n); k_++) h = (h ^ ((const uint8_t *)(p))[k_]) * 1099511628211ull
    MIX(sys->sram, SRAM_SIZE);
    MIX(sys->usb_dpram, USB_DPRAM_SIZE);
    for (int i = 0; i < 2; i++) { MIX(sys->core[i].r, sizeof sys->core[i].r); MIX(&sys->core[i].instructions, 8); }
    MIX(&sys->timer.time, sizeof sys->timer.time);
    MIX(&sys->cycles, 8);
#undef MIX
    return h;
}

static bool save_flash(rp2040_t *sys, const char *path)
{
    FILE *f = fopen(path, "wb");
    if (!f) return false;
    bool ok = fwrite(sys->flash, 1, sys->flash_size, f) == sys->flash_size;
    fclose(f);
    return ok;
}

int main(int argc, char **argv)
{
    const char *image = NULL, *vcd_path = NULL, *flash_file = NULL, *uart_in = NULL, *exit_on = NULL, *usb_in = NULL;
    double adc_v[4] = { -1, -1, -1, -1 }, temp_c = 27.0;
    struct { int bus, type, addr; } i2cdev[8]; int ni2c = 0;
    struct { int bus, cs; } spidev[2]; int nspi = 0;
    double max_time = 0;
    uint64_t max_cycles = 0;
    uint32_t flash_size = FLASH_DEFAULT_SIZE, vcd_mask = 0x3fffffffu;
    bool realtime = false, interactive = false, trace = false, stats = false, reboot = true, lockstep = false, exec_hash = false;
    int gpio_pins[NUM_GPIO], gpio_vals[NUM_GPIO], ngpio = 0;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
#define ARG() (i + 1 < argc ? argv[++i] : (usage(), exit(2), ""))
        if (!strcmp(a, "-t") || !strcmp(a, "--time")) max_time = atof(ARG());
        else if (!strcmp(a, "-c") || !strcmp(a, "--cycles")) max_cycles = strtoull(ARG(), NULL, 0);
        else if (!strcmp(a, "-r") || !strcmp(a, "--realtime")) realtime = true;
        else if (!strcmp(a, "-i") || !strcmp(a, "--interactive")) interactive = true;
        else if (!strcmp(a, "--uart-in")) uart_in = ARG();
        else if (!strcmp(a, "--usb-in")) usb_in = ARG();
        else if (!strcmp(a, "--temp")) temp_c = atof(ARG());
        else if (!strcmp(a, "--adc")) {
            int n; double v;
            if (sscanf(ARG(), "%d=%lf", &n, &v) != 2 || n < 0 || n > 3) { usage(); return 2; }
            adc_v[n] = v;
        }
        else if (!strcmp(a, "--i2c")) {
            char type[16]; int b; unsigned ad;
            if (sscanf(ARG(), "%d:%15[a-z]@%i", &b, type, (int *)&ad) != 3 || b < 0 || b > 1 || ni2c >= 8) { usage(); return 2; }
            i2cdev[ni2c].bus = b; i2cdev[ni2c].addr = (int)ad;
            i2cdev[ni2c].type = !strcmp(type, "eeprom") ? 1 : !strcmp(type, "regs") ? 2 : 0;
            if (!i2cdev[ni2c].type) { usage(); return 2; }
            ni2c++;
        }
        else if (!strcmp(a, "--spi-mem")) {
            int b, cs;
            if (sscanf(ARG(), "%d:%d", &b, &cs) != 2 || b < 0 || b > 1 || cs < 0 || cs >= NUM_GPIO || nspi >= 2) { usage(); return 2; }
            spidev[nspi].bus = b; spidev[nspi].cs = cs; nspi++;
        }
        else if (!strcmp(a, "--gpio")) {
            const char *v = ARG();
            int pin, val;
            if (sscanf(v, "%d=%d", &pin, &val) != 2 || pin < 0 || pin >= NUM_GPIO || ngpio >= NUM_GPIO) { usage(); return 2; }
            gpio_pins[ngpio] = pin; gpio_vals[ngpio++] = val;
        }
        else if (!strcmp(a, "--vcd")) vcd_path = ARG();
        else if (!strcmp(a, "--vcd-pins")) vcd_mask = (uint32_t)strtoul(ARG(), NULL, 16);
        else if (!strcmp(a, "--flash-size")) flash_size = (uint32_t)strtoul(ARG(), NULL, 0);
        else if (!strcmp(a, "--flash-file")) flash_file = ARG();
        else if (!strcmp(a, "--exit-on")) exit_on = ARG();
        else if (!strcmp(a, "--no-reboot")) reboot = false;
        else if (!strcmp(a, "--trace")) trace = true;
        else if (!strcmp(a, "--stats")) stats = true;
        else if (!strcmp(a, "--lockstep")) lockstep = true;
        else if (!strcmp(a, "--exec-hash")) { exec_hash = true; stats = true; }
        else if (!strcmp(a, "-h") || !strcmp(a, "--help")) { usage(); return 0; }
        else if (a[0] == '-') { fprintf(stderr, "unknown option %s\n", a); usage(); return 2; }
        else image = a;
#undef ARG
    }
    if (!image && !flash_file) { usage(); return 2; }

    if (flash_size & (flash_size - 1)) { fprintf(stderr, "--flash-size must be a power of two\n"); return 2; }
    rp2040_t *sys = rp2040_create(flash_size);
    sys->lockstep = lockstep;
    sys->exec_hash_on = exec_hash;
    sys->exec_hash = 1469598103934665603ull;
    if (!sys) { fprintf(stderr, "out of memory\n"); return 1; }
    sys->trace = trace;
    sys->allow_reboot = reboot;
    sys->exit_on = exit_on;

    if (flash_file) {
        FILE *f = fopen(flash_file, "rb");
        if (f) { size_t n = fread(sys->flash, 1, sys->flash_size, f); (void)n; fclose(f); }
    }
    if (image) {
        load_info_t info;
        if (!load_file(sys, image, &info)) { fprintf(stderr, "failed to load %s\n", image); return 1; }
        if (trace) fprintf(stderr, "[load] %s: %08x..%08x entry=%08x vector=%08x\n", image,
                           info.lowest, info.highest, info.entry, sys->boot_vector);
    } else {
        /* boot whatever is in the flash file */
        uint32_t sp = bus_peek32(sys, XIP_BASE + 0x100);
        if ((sp >> 24) == 0x20) { sys->boot_vector = XIP_BASE + 0x100; sys->boot_vector_valid = true; }
    }
    if (vcd_path) {
        sys->vcd = vcd_open(vcd_path, vcd_mask);
        if (!sys->vcd) fprintf(stderr, "cannot create %s\n", vcd_path);
    }
    for (int k = 0; k < ngpio; k++) gpio_drive(sys, gpio_pins[k], gpio_vals[k]);
    rp2040_reset(sys, true);
    for (int k = 0; k < 4; k++) sys->adc.volts[k] = adc_v[k];
    sys->adc.temp_c = temp_c;
    for (int k = 0; k < ni2c; k++) i2c_attach(sys, i2cdev[k].bus, i2cdev[k].type, (uint8_t)i2cdev[k].addr);
    for (int k = 0; k < nspi; k++) spi_attach_mem(sys, spidev[k].bus, spidev[k].cs);
    if (uart_in) queue_text(sys, uart_in, false);
    if (usb_in) queue_text(sys, usb_in, true);
    if (interactive) tty_raw();

    double t0 = wall_seconds(), max_lag = 0;
    for (;;) {
        /* real time: 0.5 ms of emulated time per slice, then wait for the wall clock */
        uint64_t budget = realtime ? sys->sys_hz / 2000 + 1 : 100000;
        if (max_cycles && sys->cycles + budget > max_cycles) budget = max_cycles - sys->cycles;
        if (max_time > 0) {
            double left_us = max_time * 1e6 - rp2040_time_us(sys);
            if (left_us <= 0) break;
            uint64_t c = (uint64_t)(left_us * (sys->sys_hz / 1e6)) + 1;
            if (c < budget) budget = c;
        }
        if (max_cycles && budget == 0) break;
        rp2040_run(sys, budget);
        if (sys->stop) break;
        if (interactive) {
            int ch;
            while ((ch = key_poll()) >= 0) {
                uint8_t b = (uint8_t)(ch == '\n' ? '\r' : ch);
                if (usb_cdc_ready(sys)) usb_host_send(sys, b); else uart_rx_push(sys, 0, b);
            }
        }
        if (realtime) {
            /* sleep most of the gap, then spin: the emulated clock tracks the
               wall clock to well under a millisecond */
            double emu = rp2040_time_us(sys) / 1e6, ahead = emu - (wall_seconds() - t0);
            if (ahead > 0.0015) sleep_us((long)((ahead - 0.001) * 1e6));
            while (wall_seconds() - t0 < emu) {}
            if (-ahead > max_lag) max_lag = -ahead;
        }
    }
    fflush(stdout);

    int rc = sys->stop ? sys->exit_code : 0;
    if (sys->stop && (trace || rc != 0)) fprintf(stderr, "\n[rp2040] stopped: %s\n", sys->stop_reason);
    if (trace) fprintf(stderr, "[usb] main=%08x sie_ctrl=%08x sie_status=%08x inte=%08x hstate=%d step=%d active=%d usb_hz=%u\n",
                       sys->usb.main_ctrl, sys->usb.sie_ctrl, sys->usb.sie_status, sys->usb.inte, sys->usb.hstate, sys->usb.step, sys->usb_active, sys->usb_hz);
    if (rc == 3 || trace) { cpu_dump(&sys->core[0], stderr); cpu_dump(&sys->core[1], stderr); }
    if (stats && realtime)
        fprintf(stderr, "[stats] real time: emulated clock lagged the wall clock by at most %.3f ms%s\n",
                max_lag * 1e3, max_lag > 0.002 ? " (host too slow for this firmware at full speed)" : "");
    if (stats) {
        double wall = wall_seconds() - t0;
        fprintf(stderr, "[stats] emulated %.6f s, %llu cycles @ %u Hz, core0 %llu instr, core1 %llu instr, "
                        "wall %.3f s (%.1f MHz effective), state %016llx%s%.0llx\n",
                rp2040_time_us(sys) / 1e6, (unsigned long long)sys->cycles, sys->sys_hz,
                (unsigned long long)sys->core[0].instructions, (unsigned long long)sys->core[1].instructions,
                wall, wall > 0 ? sys->cycles / wall / 1e6 : 0.0, (unsigned long long)state_hash(sys), exec_hash ? ", exec " : "", exec_hash ? (unsigned long long)sys->exec_hash : 0ull);
    }
    if (flash_file && !save_flash(sys, flash_file)) fprintf(stderr, "cannot write %s\n", flash_file);
    vcd_close(sys->vcd);
    rp2040_destroy(sys);
    return rc < 0 ? 0 : rc;
}
