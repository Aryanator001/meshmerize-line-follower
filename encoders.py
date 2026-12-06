# encoders.py - N20 hall encoder counters (rising edge on A, B gives direction)
from machine import Pin
import config as C


class Encoders:
    def __init__(self):
        self.cnt = [0, 0]                       # [left, right]
        self.sl = -1 if C.ENC_INVERT_L else 1
        self.sr = -1 if C.ENC_INVERT_R else 1
        self.la = Pin(C.ENC_L_A, Pin.IN, Pin.PULL_UP)
        self.lb = Pin(C.ENC_L_B, Pin.IN, Pin.PULL_UP)
        self.ra = Pin(C.ENC_R_A, Pin.IN, Pin.PULL_UP)
        self.rb = Pin(C.ENC_R_B, Pin.IN, Pin.PULL_UP)
        self.la.irq(trigger=Pin.IRQ_RISING, handler=self._isr_l, hard=True)
        self.ra.irq(trigger=Pin.IRQ_RISING, handler=self._isr_r, hard=True)

    def _isr_l(self, p):
        self.cnt[0] += self.sl if self.lb.value() else -self.sl

    def _isr_r(self, p):
        self.cnt[1] += self.sr if self.rb.value() else -self.sr

    def reset(self):
        self.cnt[0] = 0
        self.cnt[1] = 0

    def get(self):
        return self.cnt[0], self.cnt[1]