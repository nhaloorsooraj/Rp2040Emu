#include <stdio.h>
#include "pico/stdlib.h"

int main(void)
{
    stdio_init_all();
    printf("Hello from the emulated RP2040!\n");
    printf("float: %.4f  double: %.6f\n", 3.14159f * 2.0f, 2.718281828 * 3.0);
    return 0;
}
