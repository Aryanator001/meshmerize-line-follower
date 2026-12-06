# main.py - Meshmerize line-maze solver (Raspberry Pi Pico, MicroPython)
#
# Boot flow (one power switch):
#   power ON -> LED blinks fast for BOOT_WINDOW_MS
#     - press BOOTSEL during the blink -> CALIBRATION MODE: forget old path,
#       sweep-calibrate on the line, save, stop. (Do this in the 1-min calibration slot.)
#     - otherwise: load calibration
#         path.json missing -> DRY RUN   (explore with hand rule, save shortest path)
#         path.json present -> ACTUAL RUN (replay the shortest path fast)
import time, json, os
from machine import Pin
import config as C
from arc16 import Arc16
from motors import Motors

try:
    import rp2
    _bootsel = rp2.bootsel_button
except (ImportError, AttributeError):
    _bootsel = lambda: 0

ms = time.ticks_ms
diff = time.ticks_diff

led = Pin(C.LED_PIN, Pin.OUT, value=0)
S = Arc16()
M = Motors()

LOG = []


def log(*a):
    if C.DEBUG and len(LOG) < 120:
        LOG.append(' '.join(str(x) for x in (ms(),) + a))


def dump_log():
    if not C.DEBUG:
        return
    try:
        with open('log.txt', 'w') as f:
            f.write('\n'.join(LOG))
    except OSError:
        pass


def snap(v):
    """16 chars, LEFTMOST sensor first, 1 = white."""
    return ''.join('1' if v[i] > C.ON else '0' for i in range(15, -1, -1))

ANG = {'S': 0, 'R': 90, 'B': 180, 'L': 270}
DIR = {0: 'S', 90: 'R', 180: 'B', 270: 'L'}


# ================= helpers =================
def blink(n, on=80, off=120):
    for _ in range(n):
        led.value(1); time.sleep_ms(on)
        led.value(0); time.sleep_ms(off)


def any_on(v, group):
    for i in group:
        if v[i] > C.ON:
            return True
    return False


def count_on(v):
    n = 0
    for x in v:
        if x > C.ON:
            n += 1
    return n


def exists(name):
    try:
        os.stat(name)
        return True
    except OSError:
        return False


def save_json(name, obj):
    with open(name, 'w') as f:
        json.dump(obj, f)


def load_json(name):
    with open(name) as f:
        return json.load(f)


def run_for(l, r, t):
    M.drive(l, r)
    t0 = ms()
    while diff(ms(), t0) < t:
        pass


# ================= calibration =================
def align(timeout=800):
    """Pivot until the line is centred under the front sensors."""
    t0 = ms()
    while diff(ms(), t0) < timeout:
        e = S.error(S.read())
        if e is None:
            M.drive(-C.ALIGN_SPEED, C.ALIGN_SPEED)
            continue
        if abs(e) < 300:
            break
        s = C.ALIGN_SPEED if e > 0 else -C.ALIGN_SPEED   # e>0: line is left -> pivot left
        M.drive(-s, s)
    M.stop()


def calibrate():
    """Bot sits on a line. Swing left/right so every sensor sees white AND black."""
    S.reset_cal()
    s = C.CAL_SPEED
    for _ in range(C.CAL_SWEEPS):
        for l, r, t in ((-s, s, C.CAL_MS), (s, -s, 2 * C.CAL_MS), (-s, s, C.CAL_MS)):
            M.drive(l, r)
            t0 = ms()
            while diff(ms(), t0) < t:
                S.cal_step()
    M.stop()
    weak = S.finish_cal()
    save_json(C.CAL_FILE, S.cal_dict())
    print('cal lo', S.lo)
    print('cal hi', S.hi)
    if weak:
        print('WEAK sensors:', weak)
        blink(6, 40, 40)
    align()


# ================= line following =================
def recover(last):
    """Drifted off the line: pivot back toward where it was last seen."""
    s = C.TURN_SPEED
    if last > 0:
        M.drive(-s, s)
    else:
        M.drive(s, -s)
    t0 = ms()
    while diff(ms(), t0) < C.RECOVER_MS:
        if any_on(S.read(), C.CENTER):
            return
    # Truly lost: stop and wait until a human puts the bot back on a line.
    M.stop()
    seen = 0
    while seen < 30:
        led.value((ms() // 150) & 1)
        seen = seen + 1 if any_on(S.read(), C.CENTER) else 0
        time.sleep_ms(10)
    led.value(0)


def follow(base, arm_ms):
    """PID-follow until something happens. Returns 'J' (junction) or 'D' (dead end)."""
    last = 0
    dead = 0
    armed = False
    t0 = ms()
    kp, kd = C.KP, C.KD
    hist = [0] * 24
    hp = 0
    while True:
        v = S.read()
        n = count_on(v)
        hist[hp] = n
        hp = (hp + 1) % 24
        side = any_on(v, C.LEFT_SIDE) or any_on(v, C.RIGHT_SIDE)

        if n >= C.END_COUNT:
            log('J-endcount', n, snap(v))
            return 'J'                       # scan() will confirm the END box
        if not armed:
            if not side and diff(ms(), t0) > arm_ms:
                armed = True
        elif side or n >= C.WIDE_COUNT:
            log('J', n, snap(v))
            return 'J'

        if n == 0:
            dead += 1
            if dead >= C.DEAD_CONFIRM:
                tail = ''.join('0123456789ABCDEFG'[h] for h in hist[hp:] + hist[:hp])
                if abs(last) < C.DEAD_ERR_MAX:
                    M.stop()
                    log('D', 'err', last, 'n-history', tail)
                    dump_log()
                    return 'D'
                log('RECOVER', 'err', last, 'n-history', tail)
                recover(last)
                dead = 0
                last = 0
            continue
        dead = 0

        e = S.error(v)
        if e is None:
            e = last
        corr = int(kp * e + kd * (e - last))
        last = e
        M.drive(base - corr, base + corr)


def scan(speed):
    """Creep straight over the junction and record what exists.
    Returns 'E' for the END box, else (left, straight, right)."""
    left = right = False
    clear = endc = 0
    M.drive(speed, speed)
    v = S.read()
    t0 = ms()
    timed_out = True
    while diff(ms(), t0) < C.SCAN_TIMEOUT_MS:
        v = S.read()
        n = count_on(v)
        if n >= C.END_COUNT:
            endc += 1
            if endc >= C.END_CONFIRM:
                return 'E'
        else:
            endc = 0
        l = any_on(v, C.LEFT_SIDE)
        r = any_on(v, C.RIGHT_SIDE)
        left = left or l
        right = right or r
        if not l and not r and n < C.WIDE_COUNT:
            clear += 1
            if clear >= 2:            # both wing tips are past the branch line
                timed_out = False
                break
        else:
            clear = 0
    if timed_out and count_on(v) >= C.END_COUNT:
        return 'E'                    # still all white after the timeout -> box
    straight = any_on(v, C.CENTER)   # curved array: apex is well past the junction here
    return (left, straight, right)


def turn(d):
    if d == 'S':
        return
    s = C.TURN_SPEED
    if d == 'L':
        l, r, blind = -s, s, C.BLIND_90_MS
    elif d == 'R':
        l, r, blind = s, -s, C.BLIND_90_MS
    else:
        l, r = (-s, s) if C.UTURN_LEFT else (s, -s)
        blind = C.BLIND_180_MS
    M.drive(l, r)
    time.sleep_ms(blind)
    t0 = ms()
    while diff(ms(), t0) < C.TURN_TIMEOUT_MS:
        v = S.read()
        if any_on(v, C.MID):
            break
    M.drive(-l // 2, -r // 2)        # counter-pulse to kill overshoot
    time.sleep_ms(C.TURN_BRAKE_MS)
    M.stop()
    
def corner_or_dead():
    """Line lost: sweep to find next line. Corner ~90deg, dead end ~180deg."""
    s = C.TURN_SPEED
    if C.HAND == 'L':
        M.drive(-s, s)
    else:
        M.drive(s, -s)
    time.sleep_ms(C.BLIND_90_MS)
    t0 = ms()
    while diff(ms(), t0) < C.TURN_TIMEOUT_MS:
        if any_on(S.read(), C.MID):
            if C.HAND == 'L':
                M.drive(s // 2, -s // 2)
            else:
                M.drive(-s // 2, s // 2)
            time.sleep_ms(C.TURN_BRAKE_MS)
            M.stop()
            total = C.BLIND_90_MS + diff(ms(), t0)
            if total < C.BLIND_180_MS:
                return C.HAND
            return 'B'
    M.stop()
    return 'B'

# ================= maze logic =================

def choose(l, s, r):
    if C.HAND == 'L':
        return 'L' if l else ('S' if s else ('R' if r else 'B'))
    return 'R' if r else ('S' if s else ('L' if l else 'B'))


def simplify(p):
    """Remove dead-end detours: X B Y -> one equivalent turn (e.g. LBR->B, LBS->R, SBL->R)."""
    while len(p) >= 3 and p[-2] == 'B':
        tot = (ANG[p[-3]] + 180 + ANG[p[-1]]) % 360
        p.pop(); p.pop(); p.pop()
        p.append(DIR[tot])


def finish(path=None, raw=None):
    led.value(1)                      # rulebook: LED as soon as the box is sensed
    run_for(C.RUN_SCAN_SPEED, C.RUN_SCAN_SPEED, C.END_PUSH_MS)
    M.stop()
    log('FINISH')
    dump_log()
    if path is not None:
        save_json(C.PATH_FILE, {'path': ''.join(path), 'raw': ''.join(raw)})
        print('RAW :', ''.join(raw))
        print('PATH:', ''.join(path))
    while True:
        time.sleep(1)


def dry_run():
    path, raw = [], []
    arm = 0
    while True:
        if follow(C.DRY_SPEED, arm) == 'D':
            d = corner_or_dead()
            # already pivoted to the new line, skip turn()
        else:
            res = scan(C.DRY_SCAN_SPEED)
            if res == 'E':
                break
            l, s, r = res
            if not (l or r):
                arm = 0
                continue
            d = choose(l, s, r)
            if d != 'S':
                run_for(C.DRY_SCAN_SPEED, C.DRY_SCAN_SPEED, C.AXLE_MS)
            turn(d)
        raw.append(d)
        path.append(d)
        simplify(path)
        arm = C.ARM_MS
    finish(path, raw)

def actual_run(path):
    i = 0
    arm = 0
    while True:
        if follow(C.RUN_SPEED, arm) == 'D':
            d = corner_or_dead()
        else:
            res = scan(C.RUN_SCAN_SPEED)
            if res == 'E':
                break
            l, s, r = res
            if not (l or r):
                arm = 0
                continue
            if i < len(path):
                d = path[i]
                i += 1
                if (d == 'L' and not l) or (d == 'R' and not r) or (d == 'S' and not s):
                    d = choose(l, s, r)
            else:
                d = choose(l, s, r)
            if d != 'S':
                run_for(C.RUN_SCAN_SPEED, C.RUN_SCAN_SPEED, C.AXLE_MS)
            turn(d)
        arm = C.ARM_MS
    finish()


def follow_only():
    while True:
        follow(C.DRY_SPEED, 10 ** 9)  # never arms -> ignores junctions


# ================= boot =================
def main():
    M.stop()
    cal_mode = False
    t0 = ms()
    while diff(ms(), t0) < C.BOOT_WINDOW_MS:
        led.value((diff(ms(), t0) // 60) & 1)
        if _bootsel():
            cal_mode = True
            break
    led.value(0)

    if cal_mode:
        if exists(C.PATH_FILE):
            os.remove(C.PATH_FILE)
        blink(2)
        time.sleep_ms(700)            # hands off
        calibrate()
        blink(3, 300, 200)
        return                        # power-cycle to start the dry run

    if exists(C.CAL_FILE):
        weak = S.load_cal(load_json(C.CAL_FILE))
        if weak:
            print('WEAK sensors:', weak)
    else:
        calibrate()

    if C.FOLLOW_ONLY:
        follow_only()
    elif exists(C.PATH_FILE):
        p = load_json(C.PATH_FILE)['path']
        print('ACTUAL RUN, path =', p)
        actual_run(p)
    else:
        print('DRY RUN')
        dry_run()


try:
    main()
finally:
    M.stop()
