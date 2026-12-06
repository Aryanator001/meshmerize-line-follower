# test_speedctl.py - bot on the FLOOR, ~2 m clear straight path.
# Untethered: save this as main.py on the Pico, power from the battery, unplug USB.
# Runs ONCE and writes log.json. Delete log.json (os.remove('log.json')) to run again.
import time, math, json, os
from machine import Pin
import config as C

from motors import Motors
from encoders import Encoders

led = Pin(C.LED_PIN, Pin.OUT, value=0)
E = Encoders()
M = Motors(E)
MM = math.pi * C.WHEEL_DIAM_MM / C.COUNTS_PER_REV
LOG = []          # rows: (burst, t_ms, L mm/s, R mm/s, drift_mm, duty_L, duty_R)


def exists(n):
    try:
        os.stat(n)
        return True
    except OSError:
        return False


def blink(n, on=150, off=150):
    for _ in range(n):
        led.value(1); time.sleep_ms(on)
        led.value(0); time.sleep_ms(off)


def run(burst, name, cmd, closed, ms=1200):
    print(name)
    M.cl_reset()
    t0 = time.ticks_ms()
    last = t0
    pl, pr = E.get()
    l0, r0 = pl, pr
    while time.ticks_diff(time.ticks_ms(), t0) < ms:
        if closed:
            M.drive_cl(cmd, cmd)
        else:
            M.drive(cmd, cmd)
        now = time.ticks_ms()
        dt = time.ticks_diff(now, last)
        if dt >= 100:                         # log every 100 ms
            l, r = E.get()
            sl = (l - pl) * MM * 1000 / dt
            sr = (r - pr) * MM * 1000 / dt
            drift = ((l - l0) - (r - r0)) * MM   # + = left wheel travelled further
            try:
                dl = M.l.p.duty_u16() // 65
                dr = M.r.p.duty_u16() // 65
            except Exception:
                dl = dr = -1
            LOG.append((burst, time.ticks_diff(now, t0), int(sl), int(sr),
                        int(drift), dl, dr))
            pl, pr, last = l, r, now
        time.sleep_ms(2)
    M.stop()
    time.sleep(1)


if exists('log.json'):
    blink(10, 50, 50)          # already ran: log.json is waiting to be read
else:
    blink(3)
    time.sleep(8)              # unplug USB, put the bot on the line, step back
    run(1, 'OPEN   500', 500, False)
    run(2, 'CLOSED 500', 500, True)
    run(3, 'CLOSED 800', 800, True)
    with open('log.json', 'w') as f:
        json.dump(LOG, f)
    blink(5, 300, 200)         # done: safe to pick the bot up