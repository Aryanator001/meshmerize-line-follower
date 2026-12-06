# diag_oled.py - shows exactly which step fails
from machine import Pin, I2C
import config as C

print('USE_DISPLAY =', getattr(C, 'USE_DISPLAY', 'MISSING'))
print('OLED_ADDR   =', getattr(C, 'OLED_ADDR', 'MISSING'))

import ssd1306
print('ssd1306 import OK')

i2c = I2C(0, sda=Pin(8), scl=Pin(9), freq=400000)
print('scan:', [hex(a) for a in i2c.scan()])

o = ssd1306.SSD1306_I2C(128, 64, i2c, 0x3C)
o.fill(0)
o.text('HELLO', 0, 0, 1)
o.show()
print('drawn OK')