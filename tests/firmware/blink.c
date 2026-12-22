#include <stdio.h>
#include "pico/stdlib.h"

int main(void)
{
    stdio_init_all();
    const uint LED = 25;
    gpio_init(LED);
    gpio_set_dir(LED, GPIO_OUT);
    for (int i = 0; ; i++) {
        gpio_put(LED, i & 1);
        printf("LED %s at %llu us\n", (i & 1) ? "on " : "off", (unsigned long long)time_us_64());
        sleep_ms(500);
    }
}
