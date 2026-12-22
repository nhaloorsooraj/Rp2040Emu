/*
 * usb_hello.c - stdio over USB CDC (TinyUSB).  Prints a greeting every
 * 100 ms and echoes back any character received from the host.
 */
#include <stdio.h>
#include "pico/stdlib.h"

int main(void)
{
    stdio_init_all();
    while (!stdio_usb_connected()) sleep_ms(10);
    printf("USB hello: host connected\n");
    for (int i = 0;; i++) {
        int c = getchar_timeout_us(100000);
        if (c >= 0) printf("got '%c'\n", c);
        else printf("tick %d\n", i);
    }
}
