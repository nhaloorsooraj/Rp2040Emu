/*
 * uart_echo.c - reads characters arriving on GPIO1 (UART0 RX) and echoes
 * them, exercising the receive path end to end.
 */
#include <stdio.h>
#include "pico/stdlib.h"

int main(void)
{
    stdio_init_all();
    printf("echo ready\n");
    for (;;) {
        int c = getchar();
        printf("[%c]", c);
        if (c == '!') printf("\nECHO DONE\n");
    }
}
