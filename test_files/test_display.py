# test_display.py - bot stationary. Splash, text, then live sensor bars.
import time, json
from display import Display
from arc16 import Arc16
import config as C

D = Display()
print('display ok:', D.o is not None)

D.splash('booting')
time.sleep(2)
D.lines('LINES TEST', 'row 2', 'row 3', '0123456789ABCDEF')
time.sleep(2)

S = Arc16()
try:
    with open(C.CAL_FILE) as f:
        S.load_cal(json.load(f))
except OSError:
    pass

while True:
    v = S.read()
    n = sum(1 for x in v if x > C.ON)
    D.sensors(v, 'white: %d' % n)
    time.sleep_ms(100)