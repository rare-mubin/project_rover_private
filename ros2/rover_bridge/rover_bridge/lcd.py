"""Driver for the 3.2" ILI9341 SPI LCD (320 x 240) on the Jetson's 40-pin header.

Wiring and setup: docs/lcd.md. Pins 29 (RES) and 31 (DC) need lcd-pinmux.service at boot,
otherwise the screen stays white.
"""
import time

import numpy as np
from PIL import Image

PIN_DC = 31                    # BOARD pin numbers on the 40-pin header
PIN_RST = 29
SPI_BUS, SPI_DEV = 0, 0        # pin 24 = SPI1_CS0 = /dev/spidev0.0
MADCTL_MY, MADCTL_MX, MADCTL_MV, MADCTL_BGR = 0x80, 0x40, 0x20, 0x08


class ILI9341:
    NATIVE_W, NATIVE_H = 240, 320

    def __init__(self, speed_hz=12_000_000, rotate=90, bgr=True, invert=False):
        import spidev                      # only on the Jetson (not needed for FakeLCD)
        import Jetson.GPIO as GPIO
        self.GPIO = GPIO
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(PIN_DC, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(PIN_RST, GPIO.OUT, initial=GPIO.HIGH)
        self.spi = spidev.SpiDev()
        self.spi.open(SPI_BUS, SPI_DEV)
        self.spi.max_speed_hz = speed_hz
        self.spi.mode = 0

        madctl = {0: MADCTL_MX, 90: MADCTL_MV, 180: MADCTL_MY,
                  270: MADCTL_MX | MADCTL_MY | MADCTL_MV}[rotate] | (MADCTL_BGR if bgr else 0)
        landscape = rotate in (90, 270)
        self.width, self.height = (self.NATIVE_H, self.NATIVE_W) if landscape else (self.NATIVE_W, self.NATIVE_H)
        self._prev = None
        self._reset()
        self._init(madctl, invert)

    def _cmd(self, c, data=None):
        self.GPIO.output(PIN_DC, self.GPIO.LOW)
        self.spi.writebytes([c])
        if data:
            self.GPIO.output(PIN_DC, self.GPIO.HIGH)
            self.spi.writebytes2(data)

    def _reset(self):
        for level, wait in ((1, 0.01), (0, 0.02), (1, 0.15)):
            self.GPIO.output(PIN_RST, level)
            time.sleep(wait)

    def _init(self, madctl, invert):
        seq = [
            (0x01, None, 0.15),                                  # software reset
            (0xEF, [0x03, 0x80, 0x02], 0),
            (0xCF, [0x00, 0xC1, 0x30], 0),                       # power control B
            (0xED, [0x64, 0x03, 0x12, 0x81], 0),                 # power on sequence
            (0xE8, [0x85, 0x00, 0x78], 0),                       # driver timing A
            (0xCB, [0x39, 0x2C, 0x00, 0x34, 0x02], 0),           # power control A
            (0xF7, [0x20], 0),                                   # pump ratio
            (0xEA, [0x00, 0x00], 0),                             # driver timing B
            (0xC0, [0x23], 0), (0xC1, [0x10], 0),                # power control 1, 2
            (0xC5, [0x3E, 0x28], 0), (0xC7, [0x86], 0),          # VCOM 1, 2
            (0x36, [madctl], 0),                                 # rotation / colour order
            (0x3A, [0x55], 0),                                   # 16 bits per pixel
            (0xB1, [0x00, 0x18], 0),                             # frame rate
            (0xB6, [0x08, 0x82, 0x27], 0),                       # display function control
            (0xF2, [0x00], 0), (0x26, [0x01], 0),                # 3-gamma off, gamma curve
            (0xE0, [0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
                    0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00], 0),
            (0xE1, [0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
                    0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F], 0),
            (0x21 if invert else 0x20, None, 0),                 # inversion on / off
            (0x11, None, 0.12),                                  # sleep out
            (0x29, None, 0.02),                                  # display on
        ]
        for cmd, data, delay in seq:
            self._cmd(cmd, data)
            time.sleep(delay)

    def _send(self, rgb565, x0, y0, x1, y1):
        self._cmd(0x2A, [x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF])
        self._cmd(0x2B, [y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF])
        self._cmd(0x2C)
        self.GPIO.output(PIN_DC, self.GPIO.HIGH)
        self.spi.writebytes2(np.ascontiguousarray(rgb565[y0:y1 + 1, x0:x1 + 1]).astype(">u2").tobytes())

    def show(self, img):
        """Show a PIL image. Only the parts that changed since the last frame are sent,
        which keeps animations fast at low SPI speeds."""
        if img.size != (self.width, self.height):
            img = img.resize((self.width, self.height))
        a = np.asarray(img.convert("RGB"), dtype=np.uint16)
        rgb565 = ((a[..., 0] & 0xF8) << 8) | ((a[..., 1] & 0xFC) << 3) | (a[..., 2] >> 3)
        prev, self._prev = self._prev, rgb565
        if prev is None:
            self._send(rgb565, 0, 0, self.width - 1, self.height - 1)
            return
        diff = rgb565 != prev
        rows = np.flatnonzero(diff.any(axis=1))
        if rows.size == 0:
            return
        breaks = np.flatnonzero(np.diff(rows) > 12)          # changed rows -> bands (eyes, mouth)
        for y0, y1 in zip(np.concatenate(([rows[0]], rows[breaks + 1])),
                          np.concatenate((rows[breaks], [rows[-1]]))):
            cols = np.flatnonzero(diff[y0:y1 + 1].any(axis=0))
            self._send(rgb565, int(cols[0]), int(y0), int(cols[-1]), int(y1))

    def fill(self, color):
        self.show(Image.new("RGB", (self.width, self.height), color))

    def close(self):
        self.spi.close()
        self.GPIO.cleanup([PIN_DC, PIN_RST])


class FakeLCD:
    """Simulation: keeps the last frame instead of drawing it (shown on the web page)."""
    width, height = 320, 240

    def __init__(self):
        self.last = None

    def show(self, img):
        self.last = img

    def fill(self, color):
        self.last = Image.new("RGB", (self.width, self.height), color)

    def close(self):
        pass
