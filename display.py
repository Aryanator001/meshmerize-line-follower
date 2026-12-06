# display.py - optional OLED. Every call is safe: if the display is missing,
# loose or disabled, the methods do nothing and the bot carries on.
import framebuf
from machine import Pin, I2C
import config as C

try:
    import ssd1306
except ImportError:
    ssd1306 = None


class Display:
    def __init__(self):
        self.o = None
        if not C.USE_DISPLAY or ssd1306 is None:
            return
        try:
            i2c = I2C(0, sda=Pin(C.OLED_SDA), scl=Pin(C.OLED_SCL), freq=400000)
            self.o = ssd1306.SSD1306_I2C(128, 64, i2c, C.OLED_ADDR)
            self.o.fill(0)
            self.o.show()
        except Exception as e:
            import sys
            sys.print_exception(e)     # TEMPORARY: shows the real error
            self.o = None

    def _big(self, s, y):
        o = self.o
        k = 2 if len(s) * 16 <= 128 else 1
        fb = framebuf.FrameBuffer(bytearray(8), 8, 8, framebuf.MONO_VLSB)
        x = (128 - len(s) * 8 * k) // 2
        for ch in s:
            fb.fill(0)
            fb.text(ch, 0, 0, 1)
            if k == 1:
                o.text(ch, x, y, 1)
            else:
                for px in range(8):
                    for py in range(8):
                        if fb.pixel(px, py):
                            o.fill_rect(x + px * k, y + py * k, k, k, 1)
            x += 8 * k

    def splash(self, sub=''):
        if not self.o:
            return
        try:
            self.o.fill(0)
            self._big(C.BOT_NAME, 20)
            if sub:
                self.o.text(sub, (128 - len(sub) * 8) // 2, 48, 1)
            self.o.show()
        except Exception:
            self.o = None

    def lines(self, *rows):
        """Up to 8 rows of text, 16 chars each."""
        if not self.o:
            return
        try:
            self.o.fill(0)
            for i, t in enumerate(rows[:8]):
                self.o.text(str(t)[:16], 0, i * 8, 1)
            self.o.show()
        except Exception:
            self.o = None

    def sensors(self, v, *rows):
        """16-sensor bar graph, LEFTMOST sensor on the left, plus up to 2 text rows."""
        if not self.o:
            return
        try:
            o = self.o
            o.fill(0)
            for i in range(16):
                h = v[15 - i] * 40 // 1000
                if h > 0:
                    o.fill_rect(i * 8, 44 - h, 6, h, 1)
                else:
                    o.fill_rect(i * 8, 43, 6, 1, 1)
            for i, t in enumerate(rows[:2]):
                o.text(str(t)[:16], 0, 48 + i * 8, 1)
            o.show()
        except Exception:
            self.o = None