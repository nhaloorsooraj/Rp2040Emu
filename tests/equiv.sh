#!/bin/sh
# Proves the fast path changes nothing: every test firmware is run in the
# default mode and in --lockstep mode, and the console output, the final
# machine state hash, a hash of the cycle and address of every executed
# instruction, and the full GPIO waveform (all 30 pins) must be identical.
#   usage: tests/equiv.sh [path/to/rp2040emu]
EMU=${1:-build/rp2040emu}
DIR=$(dirname "$0")/prebuilt
T=${TMPDIR:-/tmp}/rp2040-equiv.$$
mkdir -p "$T"; fail=0

eq() {   # name, emulator args...
    name=$1; shift
    "$EMU" --exec-hash --vcd "$T/f.vcd" "$@" 2>&1 | sed 's/wall [0-9.]* s ([0-9.]* MHz effective), //' > "$T/f.txt"
    "$EMU" --exec-hash --lockstep --vcd "$T/l.vcd" "$@" 2>&1 | sed 's/wall [0-9.]* s ([0-9.]* MHz effective), //' > "$T/l.txt"
    if cmp -s "$T/f.txt" "$T/l.txt" && cmp -s "$T/f.vcd" "$T/l.vcd"; then
        echo "same $name  $(grep -o 'exec [0-9a-f]*' "$T/f.txt")"
    else
        echo "DIFF $name"; diff "$T/f.txt" "$T/l.txt" | head -6; cmp "$T/f.vcd" "$T/l.vcd"; fail=1
    fi
}

eq hello    -t 1 "$DIR/hello.uf2"
eq blink    -t 3 "$DIR/blink.uf2"
eq selftest -t 5 "$DIR/selftest.uf2"
eq periph   -t 8 --adc 0=1.65 --i2c 0:eeprom@0x50 --spi-mem 1:13 "$DIR/periph_test.uf2"
eq uart-rx  -t 1 --uart-in "hi!" "$DIR/uart_echo.uf2"
eq usb-cdc  -t 1 --usb-in Z "$DIR/usb_hello.uf2"
eq ws2812   -t 1 "$DIR/pio_ws2812.uf2"
eq bench    -t 1.2 "$DIR/bench.uf2"
rm -rf "$T"
exit $fail
