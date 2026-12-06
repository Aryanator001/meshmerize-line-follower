# test_enc_drive.py - bot on a stand, wheels in the air.
# Both counts must go UP while the wheels spin forward.
import time
from motors import Motors
from encoders import Encoders
M = Motors()
E = Encoders()
M.drive(400, 400)
for _ in range(10):
    print('L=%6d  R=%6d' % E.get())
    time.sleep_ms(200)
M.stop()