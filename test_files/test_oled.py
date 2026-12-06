# test_oled.py - find the display on GP8/GP9
from machine import Pin, I2C
i2c = I2C(0, sda=Pin(8), scl=Pin(9), freq=400000)
print([hex(a) for a in i2c.scan()])yep