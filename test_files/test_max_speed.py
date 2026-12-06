# test_maxspeed.py - bot on a stand, wheels in the air, battery connected.
# Steps duty up and prints measured speed. Stop with Ctrl+C (motors stop in finally).
import time, math
import config as C
from motors import Motors
from encoders import Encoders

M = Motors()
E = Encoders()
MM_PER_COUNT = math.pi * C.WHEEL_DIAM_MM / C.COUNTS_PER_REV


def measure(duty, settle=700, window=500):
    M.drive(duty, duty)
    time.sleep_ms(settle)                       # let speed settle
    l0, r0 = E.get()
    t0 = time.ticks_ms()
    time.sleep_ms(window)
    l1, r1 = E.get()
    dt = time.ticks_diff(time.ticks_ms(), t0)
    return (l1 - l0) * 1000 / dt, (r1 - r0) * 1000 / dt   # counts per second


print('duty  L_rpm  R_rpm  L_mm/s  R_mm/s')
try:
    for duty in (200, 300, 400, 500, 600, 700, 800, 900, 1000):
        lc, rc = measure(duty)
        print('%4d  %5.0f  %5.0f  %6.0f  %6.0f' % (
            duty,
            lc * 60 / C.COUNTS_PER_REV, rc * 60 / C.COUNTS_PER_REV,
            lc * MM_PER_COUNT, rc * MM_PER_COUNT))
finally:
    M.stop()
print('done')