# test_floor.py - bot on the FLOOR, battery connected, about 2 m clear straight path.
# Runs 4 steps of 0.6 s each. Measures the last 0.3 s of each step.
import time, math
import config as C
from motors import Motors
from encoders import Encoders

M = Motors()
E = Encoders()
MM_PER_COUNT = math.pi * C.WHEEL_DIAM_MM / C.COUNTS_PER_REV

time.sleep(3)                                   # time to place the bot and step back
E.reset()
print('duty  L_mm/s  R_mm/s')
try:
    for duty in (400, 600, 800, 1000):
        M.drive(duty, duty)
        time.sleep_ms(300)
        l0, r0 = E.get()
        t0 = time.ticks_ms()
        time.sleep_ms(300)
        l1, r1 = E.get()
        dt = time.ticks_diff(time.ticks_ms(), t0)
        print('%4d  %6.0f  %6.0f' % (duty,
              (l1 - l0) * MM_PER_COUNT * 1000 / dt,
              (r1 - r0) * MM_PER_COUNT * 1000 / dt))
finally:
    M.stop()
l, r = E.get()
print('total distance L=%.0f mm  R=%.0f mm' % (l * MM_PER_COUNT, r * MM_PER_COUNT))