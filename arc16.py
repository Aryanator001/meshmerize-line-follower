# arc16.py - fast ARC-16 reader for Raspberry Pi Pico (MicroPython)
from machine import Pin, ADC
import micropython
import config as C

_BIT = {1: 0, 2: 1, 4: 2, 8: 3}


class Arc16:
    def __init__(self):
        self.sel = [Pin(p, Pin.OUT) for p in C.SEL_PINS]
        self.en = Pin(C.MUX_EN, Pin.OUT, value=0)      # active LOW -> enabled
        self.adc = ADC(Pin(C.SIG_PIN))
        self.raw = [0] * 16
        self.val = [0] * 16
        self.high = C.LINE_IS_HIGH

        # Gray-code scan order: only ONE select pin changes per channel
        # -> 16 pin writes per scan instead of 64 (big win in MicroPython).
        gray = [i ^ (i >> 1) for i in range(16)]
        plan = []
        prev = gray[-1]
        for g in gray:
            b = _BIT[g ^ prev]
            plan.append((self.sel[b], (g >> b) & 1, g))
            prev = g
        self.plan = tuple(plan)
        for b in range(4):                      # park mux on the last channel
            self.sel[b].value((prev >> b) & 1)
        self.reset_cal()

    # ---------- raw ----------
    @micropython.native
    def read_raw(self):
        rd = self.adc.read_u16
        raw = self.raw
        for p in self.plan:
            p[0].value(p[1])
            raw[p[2]] = rd()
        return raw

    # ---------- calibration ----------
    def reset_cal(self):
        self.lo = [65535] * 16
        self.hi = [0] * 16
        self.span = [1] * 16

    def cal_step(self):
        r = self.read_raw()
        lo, hi = self.lo, self.hi
        for i in range(16):
            x = r[i]
            if x < lo[i]:
                lo[i] = x
            if x > hi[i]:
                hi[i] = x

    def finish_cal(self):
        weak = []
        for i in range(16):
            d = self.hi[i] - self.lo[i]
            if d < C.MIN_SPAN:
                weak.append(i)
            self.span[i] = d if d > 0 else 1
        return weak

    def cal_dict(self):
        return {'lo': self.lo, 'hi': self.hi}

    def load_cal(self, d):
        self.lo = list(d['lo'])
        self.hi = list(d['hi'])
        return self.finish_cal()

    # ---------- normalized 0..1000 (1000 = white line) ----------
    @micropython.native
    def read(self):
        r = self.read_raw()
        lo = self.lo
        sp = self.span
        out = self.val
        hl = self.high
        for i in range(16):
            x = (r[i] - lo[i]) * 1000 // sp[i]
            if x < 0:
                x = 0
            elif x > 1000:
                x = 1000
            out[i] = x if hl else 1000 - x
        return out

    # ---------- line position error (+ = line is to the LEFT) ----------
    @micropython.native
    def error(self, v):
        s = 0
        w = 0
        for i in range(C.FOLLOW_FIRST, C.FOLLOW_LAST + 1):
            x = v[i]
            if x > C.NOISE:
                s += x
                w += x * i
        if s == 0:
            return None
        return (w * 1000) // s - C.CENTER_POS
