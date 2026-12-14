#!/usr/bin/env python3
"""
lcd_test.py - test a 3.2" ILI9341 SPI LCD (320x240) on the Jetson Orin Nano.

Wiring (40-pin header, physical pin numbers):
    LCD GND -> pin 6        LCD VCC -> pin 2 (5V, see docs/lcd.md)
    LCD SCL -> pin 23       LCD SDA -> pin 19
    LCD RES -> pin 29       LCD DC  -> pin 31
    LCD CS  -> pin 24       LCD BLK -> pin 17 (3.3V) or unconnected

What it does:
    1. Fills the screen red, green, blue, white, black (check the colours)
    2. Draws a text screen with the orientation marked
    3. Runs a 5-second animation and prints the frame rate

Setup: docs/lcd.md. Stop the rover first: only one program can use the display.

Usage:
    python3 tools/lcd_test.py                 # defaults: landscape, 12 MHz
    python3 tools/lcd_test.py --speed 8       # lower SPI clock if the image is glitchy
    python3 tools/lcd_test.py --rotate 0      # 0/180 = portrait, 90/270 = landscape
    python3 tools/lcd_test.py --rgb           # if red and blue come out swapped
    python3 tools/lcd_test.py --invert        # if colours look like a photo negative
"""

import argparse
import os
import sys
import time

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ros2", "rover_bridge"))
from rover_bridge.lcd import ILI9341, PIN_DC, PIN_RST, SPI_BUS, SPI_DEV   # the driver the face uses


def load_font(size):
    for path in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                 "/usr/share/fonts/truetype/freefont/FreeSansBold.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size=size)


def colour_test(lcd):
    font = load_font(36)
    for name, colour, text_colour in [("RED", (255, 0, 0), "white"),
                                      ("GREEN", (0, 255, 0), "black"),
                                      ("BLUE", (0, 0, 255), "white"),
                                      ("WHITE", (255, 255, 255), "black"),
                                      ("BLACK", (0, 0, 0), "white")]:
        print(f"  screen should be {name}")
        img = Image.new("RGB", (lcd.width, lcd.height), colour)
        d = ImageDraw.Draw(img)
        d.text((lcd.width // 2, lcd.height // 2), name, font=font, fill=text_colour, anchor="mm")
        lcd.show(img)
        time.sleep(1.0)


def text_test(lcd):
    w, h = lcd.width, lcd.height
    img = Image.new("RGB", (w, h), (10, 20, 40))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, w - 1, h - 1), outline=(255, 255, 0), width=2)
    d.text((w // 2, 30), "ROVER LCD OK", font=load_font(30), fill=(0, 255, 120), anchor="mm")
    small = load_font(16)
    d.text((10, 60), f"Resolution: {w} x {h}", font=small, fill="white")
    d.text((10, 82), "Driver: ILI9341 over SPI", font=small, fill="white")
    d.text((10, 104), time.strftime("%Y-%m-%d %H:%M:%S"), font=small, fill="white")
    # Corner markers: if TOP-LEFT is not in the top-left, try another --rotate
    d.text((6, h - 24), "BOTTOM-LEFT", font=small, fill=(255, 120, 120))
    d.text((6, 130), "TOP-LEFT is the yellow corner", font=small, fill=(255, 255, 0))
    d.rectangle((0, 0, 14, 14), fill=(255, 255, 0))
    lcd.show(img)
    time.sleep(3.0)


def fps_test(lcd, seconds=5.0):
    w, h = lcd.width, lcd.height
    font = load_font(20)
    frames, x, dx = 0, 0, 6
    start = time.monotonic()
    fps = 0.0
    while time.monotonic() - start < seconds:
        img = Image.new("RGB", (w, h), (0, 0, 0))
        d = ImageDraw.Draw(img)
        d.rectangle((x, h // 2 - 25, x + 50, h // 2 + 25), fill=(255, 80, 0))
        d.text((10, 10), f"FPS: {fps:.1f}", font=font, fill="white")
        lcd.show(img)
        frames += 1
        fps = frames / (time.monotonic() - start)
        x += dx
        if x <= 0 or x + 50 >= w:
            dx = -dx
    return fps


def main():
    ap = argparse.ArgumentParser(description="ILI9341 SPI LCD test")
    ap.add_argument("--speed", type=float, default=12, help="SPI clock in MHz (default 12)")
    ap.add_argument("--rotate", type=int, choices=(0, 90, 180, 270), default=90)
    ap.add_argument("--rgb", action="store_true", help="use RGB order instead of BGR")
    ap.add_argument("--invert", action="store_true", help="turn on colour inversion")
    args = ap.parse_args()

    print(f"Opening /dev/spidev{SPI_BUS}.{SPI_DEV} at {args.speed} MHz, DC=pin {PIN_DC}, RES=pin {PIN_RST}")
    lcd = ILI9341(int(args.speed * 1e6), args.rotate, bgr=not args.rgb, invert=args.invert)
    try:
        print("1) Colour test")
        colour_test(lcd)
        print("2) Text / orientation test")
        text_test(lcd)
        print("3) Frame rate test (5 s)")
        fps = fps_test(lcd)
        print(f"   average {fps:.1f} FPS")
        img = Image.new("RGB", (lcd.width, lcd.height), (0, 0, 0))
        ImageDraw.Draw(img).text((lcd.width // 2, lcd.height // 2), f"Done - {fps:.1f} FPS",
                                 font=load_font(28), fill=(0, 255, 120), anchor="mm")
        lcd.show(img)
        print("Done.")
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        lcd.close()


if __name__ == "__main__":
    main()
