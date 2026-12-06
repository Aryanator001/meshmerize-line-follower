# motors.py - TB6612FNG driver. Speeds are -1000..1000, 0 = short brake.
from machine import Pin, PWM
import config as C


class _Motor:
    def __init__(self, in1, in2, pwm):
        self.a = Pin(in1, Pin.OUT, value=0)
        self.b = Pin(in2, Pin.OUT, value=0)
        self.p = PWM(Pin(pwm))
        self.p.freq(C.PWM_FREQ)
        self.p.duty_u16(0)
        self.inv = False

    def set(self, s):
        s = int(s)
        if self.inv:
            s = -s
        if s > 0:
            self.a.value(1); self.b.value(0)
        elif s < 0:
            self.a.value(0); self.b.value(1)
            s = -s
        else:                               # IN1 = IN2 = HIGH -> short brake
            self.a.value(1); self.b.value(1)
        if s > 1000:
            s = 1000
        self.p.duty_u16(s * 65)


class Motors:
    def __init__(self):
        self.stby = Pin(C.STBY, Pin.OUT, value=1)
        A = _Motor(C.AIN1, C.AIN2, C.PWMA)
        B = _Motor(C.BIN1, C.BIN2, C.PWMB)
        self.l, self.r = (A, B) if C.LEFT_IS_A else (B, A)
        self.l.inv = C.INVERT_LEFT
        self.r.inv = C.INVERT_RIGHT

    def drive(self, left, right):
        self.l.set(left)
        self.r.set(right)

    def stop(self):
        self.l.set(0)
        self.r.set(0)
