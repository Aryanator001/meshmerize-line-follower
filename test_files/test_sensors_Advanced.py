# test_one_sensor.py - test ONE ARC-16 sensor at a time (run from Thonny).
# Index convention (same as config.py): 0 = RIGHTMOST, 15 = LEFTMOST,
# bot facing away from you.
#
# How to use:
#   1. Set SENSOR below (0..15), or None to step through all 16 automatically.
#   2. Run. Slide black, then white tape, under that ONE sensor.
#   3. Watch RAW / MIN / MAX / SPAN. A healthy sensor shows a big SPAN
#      (>= MIN_SPAN in config.py) and the bar moves when you change surface.
#   4. White reading higher than black?  -> LINE_IS_HIGH = True in config.py.

import time
import config as C
from arc16 import Arc16

SENSOR = None          # 0..15, or None = walk through all 16 sensors
HOLD_S = 6          # seconds per sensor when SENSOR is None
SAMPLES = 8         # averaged ADC reads per print (reduces noise)
PERIOD_MS = 120     # print interval

S = Arc16()



def select(ch):
    """Drive S0..S3 directly to channel ch and let the mux settle."""
    for b in range(4):
        S.sel[b].value((ch >> b) & 1)
    time.sleep_us(50)


def read_avg(ch):
    select(ch)
    s = 0
    for _ in range(SAMPLES):
        s += S.adc.read_u16()
    return s // SAMPLES


def bar(x, width=30):
    n = x * width // 65535
    return '#' * n + '.' * (width - n)


def test(ch, seconds=None):
    lo, hi = 65535, 0
    print('--- Sensor %d (%s) ---' % (
        ch, 'right end' if ch == 0 else 'left end' if ch == 15 else 'index %d' % ch))
    t0 = time.ticks_ms()
    while True:
        x = read_avg(ch)
        if x < lo:
            lo = x
        if x > hi:
            hi = x
        span = hi - lo
        ok = 'OK  ' if span >= C.MIN_SPAN else 'WEAK'
        print('S%02d raw=%5d |%s| min=%5d max=%5d span=%5d %s'
              % (ch, x, bar(x), lo, hi, span, ok))
        time.sleep_ms(PERIOD_MS)
        if seconds is not None and time.ticks_diff(time.ticks_ms(), t0) > seconds * 1000:
            break
    return lo, hi


if SENSOR is None:
    results = []
    for ch in range(16):
        lo, hi = test(ch, HOLD_S)
        results.append((ch, lo, hi, hi - lo))
        time.sleep_ms(500)
    print('\n===== SUMMARY =====')
    for ch, lo, hi, sp in results:
        print('S%02d  min=%5d  max=%5d  span=%5d  %s'
              % (ch, lo, hi, sp, 'OK' if sp >= C.MIN_SPAN else 'WEAK/DEAD'))
else:
    test(SENSOR)