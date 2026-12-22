#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "ws2812.pio.h"

int main(void)
{
    stdio_init_all();
    PIO pio = pio0;
    uint offset = pio_add_program(pio, &ws2812_program);
    ws2812_program_init(pio, 0, offset, 2, 800000, false);
    const uint32_t colors[] = { 0xff000000, 0x00ff0000, 0x0000ff00, 0xa5a5a500 };
    for (int i = 0; i < 4; i++) pio_sm_put_blocking(pio, 0, colors[i]);
    sleep_us(200);
    printf("ws2812: sent 4 pixels on GPIO2\n");
    return 0;
}
