/* rp2040emu_api.h - small C API for embedding the emulator (used by the Lua GUI).
 * Build as a shared library: all of src/*.c except main.c, plus api/rp2040emu_api.c. */
#ifndef RP2040EMU_API_H
#define RP2040EMU_API_H
#include <stdint.h>

#ifdef _WIN32
#define EMU_API __declspec(dllexport)
#else
#define EMU_API __attribute__((visibility("default")))
#endif

typedef struct rp2040 emu_t;

EMU_API emu_t      *emu_open(const char *firmware);   /* .uf2/.elf/.bin; NULL firmware = blank chip */
EMU_API const char *emu_error(void);                  /* why the last emu_open failed */
EMU_API void        emu_close(emu_t *e);
EMU_API void        emu_reset(emu_t *e);              /* power-on reset, firmware kept */
EMU_API void        emu_run_us(emu_t *e, double us);  /* advance emulated time */
EMU_API double      emu_time_us(emu_t *e);
EMU_API uint32_t    emu_gpio_out(emu_t *e);           /* level each GPIO drives (valid where oe=1) */
EMU_API uint32_t    emu_gpio_oe(emu_t *e);            /* 1 = the chip drives this GPIO */
EMU_API uint32_t    emu_gpio_level(emu_t *e);         /* level seen on each pad */
EMU_API void        emu_gpio_drive(emu_t *e, int pin, int level);   /* 0/1, or -1 to release */
EMU_API uint32_t    emu_gpio_pulls(emu_t *e, int up);               /* pads with pull-up (up=1) / pull-down (up=0) on */
EMU_API int         emu_console_read(emu_t *e, char *buf, int max); /* UART0/USB CDC output */
EMU_API void        emu_console_write(emu_t *e, int ch);            /* keyboard -> USB CDC or UART0 */
EMU_API int         emu_stopped(emu_t *e, char *reason, int max);   /* 1 if the firmware stopped */
#endif
