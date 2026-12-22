#!/bin/sh
# Runs the prebuilt test firmware in the emulator and checks the results.
#   usage: tests/run_tests.sh [path/to/rp2040emu]
EMU=${1:-build/rp2040emu}
DIR=$(dirname "$0")/prebuilt
fail=0

check() {   # name, expected text, emulator args...
    name=$1; want=$2; shift 2
    out=$("$EMU" "$@" 2>&1)
    if printf '%s' "$out" | grep -q "$want"; then echo "ok   $name"; else echo "FAIL $name"; printf '%s\n' "$out" | tail -5; fail=1; fi
}

check hello    "Hello from the emulated RP2040"  -t 1 "$DIR/hello.uf2"
check blink    "LED on  at 250[0-9][0-9][0-9][0-9] us"                 -t 3 "$DIR/blink.uf2"
check selftest "SELFTEST DONE pass=36 fail=0"    -t 5 "$DIR/selftest.uf2"
check periph   "PERIPH DONE pass=26 fail=0"     -t 8 --adc 0=1.65 --i2c 0:eeprom@0x50 --spi-mem 1:13 "$DIR/periph_test.uf2"
check uart-rx  "\[h\]\[i\]\[!\]"                -t 1 --uart-in "hi!" "$DIR/uart_echo.uf2"
check usb-cdc  "got 'Z'"                         -t 1 --usb-in Z "$DIR/usb_hello.uf2"
check ws2812   "sent 4 pixels"                   -t 1 --vcd ws2812.vcd --vcd-pins 4 "$DIR/pio_ws2812.uf2"

if command -v python3 >/dev/null 2>&1; then
    if python3 "$(dirname "$0")/vcd_ws2812.py" ws2812.vcd 0xff0000 0x00ff00 0x0000ff 0xa5a5a5; then echo "ok   ws2812-waveform"; else echo "FAIL ws2812-waveform"; fail=1; fi
fi
rm -f ws2812.vcd
exit $fail
