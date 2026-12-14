#!/usr/bin/env python3
"""
ircut_test.py - test the IR-cut filter on the Waveshare IMX219-160 IR-Cut camera.

Wiring: camera IO pin -> header pin 7 (GPIO09). Ground is shared through pin 6.
    HIGH (3.3V) = filter OUT = NIGHT mode (sees IR, daytime colours look purple)
    LOW  (GND)  = filter IN  = DAY mode   (natural colours, IR blocked)

Usage:
    python3 ircut_test.py            # toggle day/night every 3 s, listen for a click
    python3 ircut_test.py day        # set day mode and hold until Ctrl+C
    python3 ircut_test.py night      # set night mode and hold until Ctrl+C

Run a camera live view in another terminal to watch the colours change:
    gst-launch-1.0 nvarguscamerasrc ! 'video/x-raw(memory:NVMM),width=1280,height=720' ! nvvidconv ! xvimagesink sync=false
"""

import sys
import time

import Jetson.GPIO as GPIO

PIN_IRCUT = 7  # physical (BOARD) pin number


def set_mode(night):
    GPIO.output(PIN_IRCUT, GPIO.HIGH if night else GPIO.LOW)
    print("NIGHT (filter out)" if night else "DAY   (filter in)")


def main():
    arg = sys.argv[1].lower() if len(sys.argv) > 1 else "toggle"
    if arg not in ("toggle", "day", "night"):
        sys.exit(__doc__)

    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(PIN_IRCUT, GPIO.OUT, initial=GPIO.LOW)

    try:
        if arg == "toggle":
            night = False
            while True:
                set_mode(night)
                time.sleep(3)
                night = not night
        else:
            set_mode(arg == "night")
            print("Holding. Ctrl+C to exit.")
            while True:
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        GPIO.cleanup(PIN_IRCUT)  # pin returns to input; the filter goes to the camera board's default


if __name__ == "__main__":
    main()
