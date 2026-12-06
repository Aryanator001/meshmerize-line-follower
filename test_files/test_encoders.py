# test_encoders.py - motors OFF. Turn each wheel FORWARD by hand: its count must go UP.
# Wrong sign? flip ENC_INVERT_L / ENC_INVERT_R in config.py.
# To get COUNTS_PER_REV: reset, rotate ONE wheel exactly 10 turns, divide the count by 10.
import time
from encoders import Encoders
E = Encoders()
while True:
    print('L=%6d  R=%6d' % E.get())
    time.sleep_ms(200)