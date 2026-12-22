/* bench.c - CPU-bound loop for measuring emulator speed (run with --stats). */
#include <stdio.h>
#include "pico/stdlib.h"

int main(void)
{
    stdio_init_all();
    static uint32_t buf[1024];
    uint32_t crc = 0xffffffffu, rounds = 0;
    absolute_time_t end = make_timeout_time_ms(1000);
    while (!time_reached(end)) {
        for (int i = 0; i < 1024; i++) {
            buf[i] += i;
            crc ^= buf[i];
            for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xedb88320u & -(crc & 1));
        }
        rounds++;
    }
    printf("bench: %lu rounds in 1 s, crc=%08lx\n", (unsigned long)rounds, (unsigned long)crc);
    return 0;
}
