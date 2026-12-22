/* gui_demo.c - firmware for the Lua workbench examples.
 *   GP25 (on-board LED) and GP16 blink every 500 ms.
 *   GP17 follows the button on GP15 (pressed = connected to GND, internal pull-up).
 *   GP14 follows the switch on GP13 (closed = connected to GND). */
#include <stdio.h>
#include "pico/stdlib.h"

int main(void)
{
    stdio_init_all();
    const uint outs[] = { 25, 16, 17 };
    for (int i = 0; i < 3; i++) { gpio_init(outs[i]); gpio_set_dir(outs[i], GPIO_OUT); }
    gpio_init(15); gpio_set_dir(15, GPIO_IN); gpio_pull_up(15);

    gpio_init(14); gpio_set_dir(14, GPIO_OUT);
    gpio_init(13); gpio_set_dir(13, GPIO_IN); gpio_pull_up(13);

    printf("gui_demo: GP25+GP16 blink, button GP15 -> LED GP17, switch GP13 -> LED GP14\n");
    absolute_time_t next = make_timeout_time_ms(500);
    bool on = false, last_btn = true;
    for (;;) {
        bool btn = gpio_get(15);
        gpio_put(17, !btn);
        if (btn != last_btn) { printf("button %s\n", btn ? "released" : "pressed"); last_btn = btn; }
        if (time_reached(next)) {
            on = !on; gpio_put(25, on); gpio_put(16, on);
            next = make_timeout_time_ms(500);
        }
        gpio_put(14, !gpio_get(13));
        sleep_ms(5);
    }
}
