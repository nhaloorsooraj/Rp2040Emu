/*
 * vcd.c - Value Change Dump (IEEE 1364) writer for GPIO pad levels.
 * Open the file in GTKWave or PulseView to inspect PIO / PWM / UART timing.
 */
#include "rp2040.h"
#include <stdlib.h>

struct vcd {
    FILE    *f;
    uint32_t mask;
    uint32_t last;
    bool     first;
};

vcd_t *vcd_open(const char *path, uint32_t mask)
{
    FILE *f = fopen(path, "w");
    if (!f) return NULL;
    vcd_t *v = calloc(1, sizeof *v);
    v->f = f; v->mask = mask; v->first = true;
    fprintf(f, "$date RP2040 emulator $end\n$version rp2040emu $end\n$timescale 1ps $end\n");
    fprintf(f, "$scope module rp2040 $end\n");
    for (int i = 0; i < NUM_GPIO; i++)
        if (mask >> i & 1) fprintf(f, "$var wire 1 %c gpio%d $end\n", '!' + i, i);
    fprintf(f, "$upscope $end\n$enddefinitions $end\n");
    return v;
}

void vcd_sample(vcd_t *v, uint64_t t, uint32_t levels)
{
    if (!v) return;
    uint32_t ch = (levels ^ v->last) & v->mask;
    if (!ch && !v->first) return;
    fprintf(v->f, "#%llu\n", (unsigned long long)t);
    for (int i = 0; i < NUM_GPIO; i++)
        if ((v->mask >> i & 1) && (v->first || (ch >> i & 1)))
            fprintf(v->f, "%u%c\n", (levels >> i) & 1, '!' + i);
    v->last = levels;
    v->first = false;
}

void vcd_close(vcd_t *v)
{
    if (!v) return;
    fclose(v->f);
    free(v);
}
