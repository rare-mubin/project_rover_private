# 3.2" ILI9341 SPI LCD on the Jetson Orin Nano: setup guide

How to connect the 3.2" ILI9341 SPI display (320×240, 8 pins) to the Jetson Orin Nano Super
and run the robot face, including every problem we hit and how each was fixed.

**Tested on:** Jetson Orin Nano Engineering Reference Developer Kit Super, JetPack/L4T **R39.2.2**,
Python 3.12.

In the rover the LCD shows the **robot face** (`face_node.py`), which follows what the robot is
doing (section 6). From the person's LCD project; everything it needs is now in this project.

| File | What it is |
|---|---|
| `ros2/rover_bridge/rover_bridge/lcd.py` | Display driver (`ILI9341` class), used by the face |
| `ros2/rover_bridge/rover_bridge/eyes.py` | Animated face: eyes and mouth, moods, scenes (was `robot_eyes.py`) |
| `ros2/rover_bridge/rover_bridge/face_node.py` | ROS node: picks the face from the robot's state, draws it on the LCD |
| `tools/lcd_test.py` | Display test: colours, text, frame rate (stop the rover first) |
| `tools/lcd-pinmux.service` | Boot service that lets pins 29, 31 (LCD) and 7 (camera IR-cut) work as outputs |
| `firmware/lcdarduino/lcdarduino.ino` | Arduino UNO R4 test sketch, to check the display on its own |

---

## Quick setup (if you know what you're doing)

```bash
# 1. Enable SPI1 on the header (pins 19, 21, 23, 24, 26) and reboot
sudo /opt/nvidia/jetson-io/jetson-io.py

# 2. Python module
pip3 install spidev            # add --break-system-packages if pip refuses

# 3. Make pins 29, 31 (and 7 for the camera) usable as outputs at every boot
sudo cp tools/lcd-pinmux.service /etc/systemd/system/
sudo systemctl enable --now lcd-pinmux.service

# 4. Test the display, then start the rover (the face starts with it)
python3 tools/lcd_test.py
ros2 launch rover_bridge rover.launch.py
```

The rest of this guide explains each step.

---

## 1. Wiring

The display's pins are labelled **GND, VCC, SCL, SDA, RES, DC, CS, BLK**.
Despite the names **SCL and SDA**, this is **SPI, not I2C**: SCL is the SPI clock and SDA is SPI data (MOSI).

| LCD pin | Jetson 40-pin header | Function |
|---|---|---|
| GND | **Pin 6** (GND) | Ground |
| VCC | **Pin 2** (5V) | Power. Use 5V: the board has its own 3.3V regulator (see Troubleshooting C) |
| SCL | **Pin 23** (SPI1_SCLK) | SPI clock |
| SDA | **Pin 19** (SPI1_MOSI) | SPI data |
| RES | **Pin 29** (GPIO01) | Reset |
| DC | **Pin 31** (GPIO11) | Data / command select |
| CS | **Pin 24** (SPI1_CS0) | Chip select, which is `/dev/spidev0.0` |
| BLK | **Pin 17** (3.3V), or leave it unconnected | Backlight. Most boards keep it on when unconnected |

**Finding pins:** pin 1 is the corner pin next to the small triangle or "1" on the board.
Odd-numbered pins are on one row and even-numbered pins on the other.

- **Do not** connect SCL or SDA to pins 3 and 5. Those are the I2C pins.
- Pins 13, 16, 18 and 22 belong to the second SPI bus (SPI3). Leave them free.
- The Jetson's data pins use 3.3V logic, which the display accepts directly, so **no level shifter is needed**.
- The 8-pin module has **no SDO/MISO pin**, so the Jetson can't read anything back from it. This means software
  can't detect whether the display is connected; check by looking at it.

### Wires

- Use **short wires, 10 cm or less**, ideally female-to-female Dupont, 2.54 mm pitch, stranded, 24–28 AWG
  (26 AWG is ideal for Dupont crimps).
- Keep **SCL away from SDA**, or run the GND wire between them. Avoid ribbon cables that keep them side by side.
- A second GND wire (e.g. Jetson pin 25 to the display's GND) helps at higher speeds.
- On the rover, fix the connectors in place (Dupont housing, hot glue or tape) so vibration can't loosen them.
- Most important wires for reliability: **SCL > GND > SDA > CS/DC**. RES, VCC and BLK don't affect speed.

---

## 2. Enable SPI1 on the 40-pin header

`/dev/spidev0.0` exists even without this step, but by default **pins 19, 23 and 24 are not connected
to the SPI controller**. Data is sent and never leaves the chip.

```bash
sudo /opt/nvidia/jetson-io/jetson-io.py
```
1. **Configure Jetson 40pin Header**, then **Configure header pins manually**
2. Tick **spi1** (pins 19, 21, 23, 24, 26)
3. **Back**, then **Save pin changes**, then **Save and reboot to reconfigure pins**

### Keep the camera working

jetson-io writes a new `JetsonIO` boot entry in `/boot/extlinux/extlinux.conf` and **drops any existing
overlays**, which on this rover means the IMX219 camera. Afterwards, edit the `OVERLAYS` line of the
`LABEL JetsonIO` entry so it loads both:

```
OVERLAYS /boot/tegra234-p3767-camera-p3768-imx219-A.dtbo,/boot/jetson-io-hdr40-user-custom.dtbo
```
```bash
sudo nano /boot/extlinux/extlinux.conf      # then reboot
```

### Check that it worked (after the reboot)

```bash
P=/proc/device-tree/bus@0/pinmux@2430000/exp-header-pinmux
for n in $P/*/; do echo "$(basename $n): $(tr -d '\0' < $n/nvidia,function)"; done
```
It should list `hdr40-pin19`, `21`, `23`, `24` and `26` with the function `spi1`.

`/dev/spidev0.0` should be SPI controller `3210000.spi`, the one wired to those pins:
```bash
readlink -f /sys/class/spidev/spidev0.0/device     # .../3210000.spi/...
```

---

## 3. Fix pins 29 and 31 (RES and DC)

On JetPack 6 and later, header pins 29 and 31 start up set to **input + tristate** at the hardware level.
Jetson.GPIO still accepts commands to switch them, but **the voltage on the pin never changes**.
The display then stays stuck in reset or treats every command as pixel data, and the screen stays **white**.

Check the pin registers:
```bash
sudo busybox devmem 0x2430068     # pin 29 (RES)
sudo busybox devmem 0x2430070     # pin 31 (DC)
```

| Value | Meaning |
|---|---|
| `0x00000058` | **Broken**: `0x40` input + `0x10` tristate + `0x08` pull-up |
| `0x00000008` | **Good**: output, driven, pull-up kept |

Fix temporarily (lost at reboot):
```bash
sudo busybox devmem 0x2430068 w 0x08
sudo busybox devmem 0x2430070 w 0x08
```

Fix permanently with the boot service:
```bash
sudo cp tools/lcd-pinmux.service /etc/systemd/system/
sudo systemctl enable --now lcd-pinmux.service
systemctl status lcd-pinmux.service    # should show "active (exited)"
```

The service file, for reference (`tools/lcd-pinmux.service`; pin 7 is the camera's IR-cut):
```ini
[Unit]
Description=Set Jetson header pins 29, 31 (LCD RES/DC) and 7 (IR-cut) to GPIO output
After=multi-user.target

[Service]
Type=oneshot
ExecStart=/usr/bin/busybox devmem 0x2430068 w 0x08
ExecStart=/usr/bin/busybox devmem 0x2430070 w 0x08
ExecStart=/usr/bin/busybox devmem 0x2448030 w 0x08
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
```

---

## 4. Software

Already installed on JetPack: **Jetson.GPIO, Pillow, numpy**. Only `spidev` is needed:
```bash
pip3 install spidev            # or: pip3 install --break-system-packages spidev
```

Permissions: your user must be in the **`gpio`** group, which owns `/dev/spidev*` and the GPIO lines.
Then no `sudo` is needed to run the scripts.
```bash
groups                          # should include gpio
sudo usermod -aG gpio $USER     # if not, then log out and back in
```

---

## 5. Test the display: `lcd_test.py`

```bash
python3 tools/lcd_test.py          # stop the rover first: only one program can use the display
```
It shows red, green, blue, white and black screens with the colour name, then a text screen with a yellow
square in the top-left corner, then a 5-second animation, and prints the frame rate.

| Option | Use it when |
|---|---|
| `--speed 8` | The image is glitchy (default is **12** MHz) |
| `--rotate 0/90/180/270` | The picture is upside down or sideways (default 90 = landscape) |
| `--rgb` | Red and blue are swapped |
| `--invert` | Colours look like a photo negative |

**Speed:** the driver only sends the **parts of the screen that changed** since the last frame, so
animations reach about 100 FPS even at 12 MHz. A frame where the whole screen changes still takes about 0.1 s at 12 MHz.

---

## 6. Robot face (`face_node.py`)

Started by `ros2 launch rover_bridge rover.launch.py` (launch option `face:=false` turns it off).
It also sends its picture to the web control panel (Face card), and in simulation
(`sim:=true`) only to the panel.

| The robot is ... | The face |
|---|---|
| idle, or standing still for 15 s | plays its own little scenes: looks around, chats, dozes off and wakes up |
| mapping | **scanning**: a light sweeps down the eyes, looks left and right |
| driving to a goal | **focused**, looks where it is going |
| driving by hand | looks where it is going |
| switching mode | surprised, then sleepy while the mode starts |
| arrived | happy bounce |
| navigation failed | **confused** (one eye squints, looks around), then sad |
| Find position | **dizzy**: turning spiral eyes |
| stopped by the ultrasonics | **scared**: tall eyes, shaking |
| seeing a person (camera detection on) | **love**: beating heart eyes, then looks at them |
| air-quality alarm | **sick**: green, drooping |

**Changing the face by hand:** in the control panel's **Face** card, pick a face:
- **Follow the robot** (default): the reactions above.
- **Own scenes**: random little scenes, ignoring the robot.
- a mood (normal, happy, angry, sad, surprised, sleepy, suspicious, focused, scanning, dizzy,
  scared, confused, love, sick): keeps that face until you choose again.

The scene buttons below play a short animation once. From a terminal:
```bash
ros2 topic pub --once /face/command std_msgs/msg/String "{data: '{\"mood\": \"love\"}'}"
ros2 topic pub --once /face/command std_msgs/msg/String "{data: '{\"scene\": \"dizzy\"}'}"
ros2 topic pub --once /face/command std_msgs/msg/String "{data: '{\"follow\": true}'}"
```

The moods (their shapes in `MOODS`, mouths in `MOUTHS`) and scenes (`SCENES`) are in `eyes.py`;
new faces go there;
the rules above are in `face_node.py` (`base_behaviour` and the `on_...` functions).

## 7. Troubleshooting

### A. Screen completely dark, no backlight
- No power. Check **VCC to pin 2 (5V)** and **GND to pin 6**.
- Connect **BLK to pin 17 (3.3V)**. Some boards keep the backlight off unless BLK is pulled high.

### B. Screen white (backlight on, nothing drawn)
Power is fine, but the display isn't getting or accepting commands. Check in this order:
1. **SPI1 not enabled on the header.** See section 2 and check the `exp-header-pinmux` listing.
2. **Pins 29/31 stuck as input.** See section 3. `devmem` reads `0x58` instead of `0x08`.
   Most common after a **reboot without the boot service installed**.
3. **Wiring.** Count pins from pin 1 again: SCL to 23, SDA to 19, CS to 24, DC to 31, RES to 29.
   Being one pin off, or on the wrong row, is the usual mistake.
4. **Power:** move VCC to 5V (see C).
5. **Loopback test**, to prove SPI reaches the header. Disconnect the LCD's SDA wire, put a jumper from
   **pin 19 to pin 21**, then run:
   ```bash
   python3 -c "import spidev; s=spidev.SpiDev(); s.open(0,0); s.max_speed_hz=1000000; print(s.xfer2([0xA5,0x5A,0x12]))"
   ```
   `[165, 90, 18]` means SPI works on the header. `[0, 0, 0]` or `[255, 255, 255]` means the problem is on the Jetson side (section 2).
6. **Test the display on an Arduino** with `lcdarduino.ino`. If it works there, the display is fine and
   the problem is on the Jetson side.

### C. VCC: 3.3V vs 5V
Most of these boards have a small regulator on VCC (a 3-pin chip, often marked 662K or 1117).
Fed 3.3V, it puts out only about 2.8V. The backlight lights up but the controller doesn't work reliably.
**Use 5V on pin 2.** The data pins stay at 3.3V, which is correct.

### D. Image glitchy, garbled, or random pixels
- **Lower the speed:** `--speed 8`. The ILI9341 is officially rated for only about **10 MHz** SPI writes;
  higher speeds only work with short, good wiring.
- **Change the wires**, in this order: SCL, GND, SDA. Shorter is better.
- **Glitches that worked before**: a wire has gone bad, usually a loose female Dupont contact. That's what happened here:
  24 MHz worked, the cable failed, and the replacement only worked at 12 MHz.
- **Glitches that stay on screen:** the driver only redraws changed areas, so a corrupted pixel stays until
  that area changes. That's a sign the speed is too high for the wiring.

### E. Colours wrong
- Red and blue swapped: `--rgb`
- Negative / inverted colours: `--invert`

### F. Picture upside down or sideways
`--rotate 0`, `90`, `180` or `270`. In the test, the yellow square should be top-left.

### G. `ModuleNotFoundError: No module named 'spidev'`
`pip3 install spidev`, or `pip3 install --break-system-packages spidev`.

### H. `GPIOError: [Errno 16] ... Device or resource busy`
Another program is already using the display: the rover's face (stop the rover) or a `lcd_test.py`
still running. Find it with `pgrep -af "face|lcd_test"` and stop it with Ctrl+C.

### I. `Permission denied` on `/dev/spidev0.0` or the GPIO lines
Add yourself to the `gpio` group (section 4), then log out and back in.

### J. Warning: `Could not open /dev/mem for pinmux check`
Harmless. Jetson.GPIO can't check the pin hardware settings without root. That check is what would have
caught the pin 29/31 problem; read the registers with `devmem` yourself instead (section 3).

### K. `ValueError: y1 must be greater than or equal to y0` in eyes.py
Fixed: Pillow failed on very thin rounded rectangles during a blink. The `_rrect` helper rounds the
coordinates and limits the corner radius.

### N. The face is only on the web page, not on the LCD
The face node logs `LCD not available (...)` at start: see B, H and I.

### L. Camera stopped working after jetson-io
jetson-io dropped the camera overlay. Add it back to the `OVERLAYS` line (section 2).

### M. Works now, white again after a reboot
The pin 29/31 fix didn't run. Check:
```bash
systemctl status lcd-pinmux.service
sudo busybox devmem 0x2430068     # must be 0x00000008
```

---

## 8. Reference

| Item | Value |
|---|---|
| Display | 3.2" TFT, ILI9341, 320×240, 16-bit colour (RGB565), SPI mode 0 |
| SPI device | `/dev/spidev0.0` = SPI1 (`3210000.spi`), CS0 on pin 24 |
| Default SPI speed | 12 MHz (24 MHz works only with short, good wires) |
| RES / DC pins | 29 / 31 (BOARD numbering), pinmux registers `0x2430068` / `0x2430070` |
| Pinmux bits | `0x40` input, `0x10` tristate, `0x08` pull-up, `0x400` special function |
| Full frame | 153,600 bytes; about 0.1 s at 12 MHz |
