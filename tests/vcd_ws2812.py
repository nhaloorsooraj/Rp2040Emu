"""Decode a WS2812 bit stream on the first signal of a VCD file and compare
it with the expected 24-bit GRB words given on the command line."""
import sys

def main(path, *expected):
    t, ev = None, []
    for line in open(path):
        line = line.strip()
        if line.startswith('#'):
            t = int(line[1:])
        elif line[:1] in ('0', '1') and t is not None:
            ev.append((t, int(line[0])))
    ev = ev[1:]                                   # drop the initial value dump
    highs = [(b[0] - a[0]) / 1e6 for a, b in zip(ev, ev[1:]) if a[1] == 1]
    bits = ''.join('1' if h > 0.55 else '0' for h in highs)
    words = [int(bits[i:i + 24], 2) for i in range(0, len(bits) - 23, 24)]
    want = [int(x, 16) for x in expected]
    print('decoded:', ' '.join('%06x' % w for w in words))
    return 0 if words == want else 1

if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
