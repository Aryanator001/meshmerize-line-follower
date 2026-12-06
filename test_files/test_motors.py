# test_motors.py - bot on a stand, wheels in the air. Each wheel must spin FORWARD.
# Wrong wheel?  flip LEFT_IS_A.  Wrong direction? flip INVERT_LEFT / INVERT_RIGHT.
import time
from motors import Motors
M = Motors()
for name, l, r in (('LEFT fwd', 400, 0), ('RIGHT fwd', 0, 400),
                   ('BOTH fwd', 400, 400), ('PIVOT LEFT', -400, 400)):
    print(name)
    M.drive(l, r)
    time.sleep(1.5)
    M.stop()
    time.sleep(0.7)
print('done')
