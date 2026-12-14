"""Animated robot face for the LCD: two eyes and a mouth with moods and little scenes.

From the person's robot_eyes.py (LCD project). The face node (face_node.py) decides what the
face does from the robot's state; this file only animates and draws it.

    eyes = RobotEyes()                # auto mode: plays random scenes by itself
    eyes.set_auto(False)              # take control
    eyes.set_mood("happy"); eyes.look(0.5, 0); eyes.blink(); eyes.talk(2); eyes.play("sleep")
    img = eyes.frame()                # one 320 x 240 picture; call ~30 times a second
"""
import math
import random
import time

from PIL import Image, ImageDraw

W, H = 320, 240
BG = (0, 0, 0)

# Mood shapes. Lids are fractions of the eye height.
#   top    : top lid coverage          slant : + = angry (inner side lower), - = sad (outer side lower)
#   bottom : bottom lid (happy smile)  w/h/r : eye width, height, corner radius
MOODS = {
    "normal":     dict(w=86, h=110, r=24, top=0.00, slant=0.00, bottom=0.00, color=(0, 210, 255)),
    "happy":      dict(w=92, h=104, r=30, top=0.00, slant=0.00, bottom=0.55, color=(0, 255, 170)),
    "angry":      dict(w=90, h=96,  r=16, top=0.10, slant=0.42, bottom=0.00, color=(255, 50, 30)),
    "sad":        dict(w=82, h=100, r=24, top=0.08, slant=-0.40, bottom=0.00, color=(70, 120, 255)),
    "surprised":  dict(w=96, h=128, r=44, top=0.00, slant=0.00, bottom=0.00, color=(0, 230, 255)),
    "sleepy":     dict(w=90, h=100, r=20, top=0.58, slant=-0.06, bottom=0.10, color=(0, 140, 200)),
    "suspicious": dict(w=92, h=90,  r=16, top=0.38, slant=0.08, bottom=0.18, color=(255, 200, 0)),
    # faces for what the robot does (face_node.py)
    "focused":    dict(w=98, h=74,  r=18, top=0.22, slant=0.14, bottom=0.12, color=(0, 255, 120)),   # driving to a goal
    "scanning":   dict(w=86, h=110, r=22, top=0.00, slant=0.00, bottom=0.00, color=(0, 170, 255)),   # mapping: scan line
    "dizzy":      dict(w=92, h=104, r=46, top=0.00, slant=0.00, bottom=0.00, color=(200, 120, 255)),  # spiral eyes
    "scared":     dict(w=70, h=124, r=30, top=0.00, slant=-0.18, bottom=0.00, color=(150, 210, 255)), # obstacle stop
    "confused":   dict(w=88, h=104, r=24, top=0.10, slant=0.00, bottom=0.00, color=(255, 170, 40), wink=0.45),
    "love":       dict(w=92, h=104, r=30, top=0.00, slant=0.00, bottom=0.00, color=(255, 70, 150)),   # heart eyes
    "sick":       dict(w=84, h=96,  r=22, top=0.30, slant=-0.20, bottom=0.10, color=(130, 210, 40)),  # bad air
}
# Mouth shapes, merged into MOODS.
#   mw    : mouth width                curve : + = smile, - = frown (pixels)
#   mopen : how far the mouth is open  tilt  : one corner higher than the other (pixels)
MOUTHS = {
    "normal":     dict(mw=56, curve=7,   mopen=0,  tilt=0),
    "happy":      dict(mw=88, curve=20,  mopen=18, tilt=0),
    "angry":      dict(mw=66, curve=-12, mopen=4,  tilt=0),
    "sad":        dict(mw=58, curve=-16, mopen=0,  tilt=0),
    "surprised":  dict(mw=30, curve=0,   mopen=30, tilt=0),
    "sleepy":     dict(mw=26, curve=0,   mopen=7,  tilt=0),
    "suspicious": dict(mw=50, curve=-2,  mopen=0,  tilt=9),
    "focused":    dict(mw=40, curve=0,   mopen=0,  tilt=0),
    "scanning":   dict(mw=44, curve=4,   mopen=0,  tilt=0),
    "dizzy":      dict(mw=56, curve=-4,  mopen=10, tilt=12),
    "scared":     dict(mw=46, curve=-6,  mopen=16, tilt=0),
    "confused":   dict(mw=48, curve=-3,  mopen=0,  tilt=14),
    "love":       dict(mw=80, curve=18,  mopen=12, tilt=0),
    "sick":       dict(mw=50, curve=-10, mopen=4,  tilt=6),
}
for _m, _p in MOUTHS.items():
    MOODS[_m].update(_p)
    MOODS[_m].setdefault("wink", 1.0)       # right eye height (1 = same as the left)
NUMERIC = ("w", "h", "r", "top", "slant", "bottom", "mw", "curve", "mopen", "tilt", "wink")

EYE_GAP = 150          # distance between eye centres
EYE_Y = 96             # eye centre height (screen is 240 tall)
EYE_SCALE = 0.88       # eyes a little shorter so the mouth fits
MOUTH_Y = 204          # mouth centre height
MOUTH_LW = 9           # mouth line thickness
LOOK_X, LOOK_Y = 34, 22  # max pixel offset when looking (keeps eyes on screen)


def lerp(a, b, t):
    return a + (b - a) * t


def _rrect(d, x0, y0, x1, y1, r, fill):
    """Rounded rectangle that never trips Pillow's radius/rounding check."""
    x0, y0, x1, y1 = round(x0), round(y0), round(x1), round(y1)
    r = int(max(0, min(r, (x1 - x0) // 2 - 1, (y1 - y0) // 2 - 1)))
    if r <= 0:
        d.rectangle((x0, y0, x1, y1), fill=fill)
    else:
        d.rounded_rectangle((x0, y0, x1, y1), radius=r, fill=fill)


def _rnd_look(xr=1.0, yr=0.7):
    return (random.uniform(-xr, xr), random.uniform(-yr, yr))


# --- auto-mode scenes ----------------------------------------------------
# Each scene is a list of steps. A step can set: mood, look (x, y), open (0 closed .. 1 open),
# fx ("bounce", "shake", "roll", "nod" or None), blink (True), talk (seconds of mouth
# movement), and hold (seconds to wait).
def scene_idle():
    steps = []
    for _ in range(random.randint(2, 4)):
        steps.append(dict(mood="normal", look=_rnd_look() if random.random() < 0.7 else (0, 0),
                          hold=random.uniform(0.7, 2.0)))
    steps.append(dict(look=(0, 0), hold=random.uniform(1.0, 2.5)))
    return steps


def scene_curious():
    s = random.choice((-1, 1))
    return [dict(mood="normal", look=(0.9 * s, -0.4), hold=0.9),
            dict(mood="surprised", hold=0.6),
            dict(look=(0.95 * s, -0.5), blink=True, hold=0.8),
            dict(mood="happy", look=(0, 0), fx="nod", hold=1.4),
            dict(mood="normal", fx=None, hold=0.8)]


def scene_happy():
    return [dict(mood="happy", look=(0, -0.2), fx="bounce", hold=2.2),
            dict(fx=None, look=(0, 0), hold=1.0),
            dict(mood="normal", hold=0.6)]


def scene_suspicious():
    return [dict(mood="suspicious", look=(-1, 0.1), hold=1.0),
            dict(look=(1, 0.1), hold=1.0),
            dict(look=(-1, 0.1), hold=0.7),
            dict(look=(0, 0), hold=1.0),
            dict(mood="normal", hold=0.5)]


def scene_angry():
    return [dict(mood="angry", look=(0, 0.1), hold=0.8),
            dict(fx="shake", talk=0.8, hold=1.0),
            dict(fx=None, hold=1.2),
            dict(mood="normal", blink=True, hold=0.6)]


def scene_sad():
    return [dict(mood="sad", look=(-0.3, 0.9), hold=2.0),
            dict(blink=True, hold=0.4),
            dict(look=(0.3, 0.9), hold=1.5),
            dict(mood="normal", look=(0, 0), hold=0.8)]


def scene_surprised():
    return [dict(mood="surprised", look=(0, -0.3), hold=0.3),
            dict(blink=True, hold=0.25),
            dict(blink=True, hold=0.9),
            dict(mood="happy", look=(0, 0), hold=1.2),
            dict(mood="normal", hold=0.5)]


def scene_roll():
    return [dict(mood="normal", fx="roll", hold=2.0),
            dict(fx=None, mood="suspicious", look=(0, 0), hold=0.8),
            dict(mood="normal", hold=0.5)]


def scene_sleep():
    return [dict(mood="sleepy", look=(0, 0.3), hold=1.5),
            dict(open=0.5, hold=1.2),
            dict(open=0.8, hold=0.6),            # trying to stay awake
            dict(open=0.25, hold=1.0),
            dict(open=0.0, look=(0, 0.5), hold=random.uniform(2.5, 4.5)),   # asleep
            dict(open=1.0, mood="surprised", look=(0, 0), hold=0.7),        # wakes up!
            dict(blink=True, hold=0.3),
            dict(mood="normal", hold=0.8)]


def scene_chatter():
    return [dict(mood="happy", look=(0, -0.1), talk=1.6, hold=1.8),
            dict(mood="normal", look=(0.4, 0), hold=0.5),
            dict(look=(-0.2, 0), talk=1.2, hold=1.4),
            dict(mood="happy", look=(0, 0), fx="nod", hold=1.0),
            dict(mood="normal", fx=None, hold=0.6)]


def scene_love():
    return [dict(mood="love", look=(0, -0.2), fx="bounce", talk=0.8, hold=2.2),
            dict(fx=None, mood="happy", hold=0.8)]


def scene_dizzy():
    return [dict(mood="dizzy", fx="roll", hold=2.5), dict(fx=None, look=(0, 0), blink=True, hold=0.6)]


def scene_scared():
    return [dict(mood="scared", look=(0, 0.2), fx="shake", hold=1.0),
            dict(fx=None, hold=0.8), dict(mood="normal", blink=True, hold=0.4)]


def scene_confused():
    return [dict(mood="confused", look=(0.6, -0.3), hold=1.2), dict(look=(-0.6, -0.3), hold=1.0),
            dict(mood="sad", look=(0, 0.4), hold=1.4)]


def scene_sick():
    return [dict(mood="sick", look=(0, 0.3), fx="nod", hold=2.0), dict(fx=None, hold=1.5)]


SCENES = {
    "idle": (scene_idle, 6), "curious": (scene_curious, 2), "happy": (scene_happy, 2),
    "suspicious": (scene_suspicious, 1), "angry": (scene_angry, 1), "sad": (scene_sad, 1),
    "surprised": (scene_surprised, 1), "roll": (scene_roll, 1), "sleep": (scene_sleep, 1),
    "chatter": (scene_chatter, 2), "confused": (scene_confused, 1),
    "love": (scene_love, 0), "dizzy": (scene_dizzy, 0), "scared": (scene_scared, 0), "sick": (scene_sick, 0),
}


class RobotEyes:
    def __init__(self, mood="normal", auto=True, mouth=True):
        self.mouth = mouth
        self.talk_until = 0.0
        self.cur = {k: float(v) for k, v in MOODS[mood].items() if k != "color"}
        self.cur_color = list(MOODS[mood]["color"])
        self.mood = mood
        self.look_cur = [0.0, 0.0]
        self.look_tgt = [0.0, 0.0]
        self.open_cur = self.open_tgt = 1.0
        self.fx = None
        self.blink_start = None
        self.blink_len = 0.16
        now = time.monotonic()
        self.next_blink = now + random.uniform(1.5, 4)
        self.steps = []          # remaining steps of the current scene
        self.step_end = 0.0
        self.last_scene = None
        self.auto = auto

    # --- controls --------------------------------------------------------
    def set_mood(self, mood):
        if mood in MOODS:
            self.mood = mood

    def look(self, x, y):
        """x, y in -1..1 (left/up negative)."""
        self.look_tgt = [max(-1, min(1, x)), max(-1, min(1, y))]

    def blink(self, length=0.16):
        if self.blink_start is None:
            self.blink_start = time.monotonic()
            self.blink_len = length

    def set_auto(self, on):
        """Turn auto mode on/off. Turning it off stops the current scene."""
        self.auto = on
        if not on:
            self.steps = []
            self.fx = None
            self.open_tgt = 1.0

    def play(self, name):
        """Play one auto-mode scene now (works in manual mode too)."""
        self.steps = list(SCENES[name][0]())
        self.step_end = 0.0
        self.last_scene = name

    # --- animation -------------------------------------------------------
    def _apply_step(self, step, now):
        if "mood" in step:
            self.set_mood(step["mood"])
        if "look" in step:
            self.look(*step["look"])
        if "open" in step:
            self.open_tgt = step["open"]
        if "fx" in step:
            self.fx = step["fx"]
        if step.get("talk"):
            self.talk(step["talk"])
        if step.get("blink"):
            self.blink_start = None
            self.blink()
        self.step_end = now + step.get("hold", 1.0)

    def _auto(self, now):
        # natural blinking (not while the eyes are closing / asleep)
        if now >= self.next_blink:
            if self.open_tgt > 0.6:
                self.blink()
            self.next_blink = now + (0.35 if random.random() < 0.15 else random.uniform(2, 5.5))

        # run scene steps
        if now >= self.step_end:
            if not self.steps and self.auto:
                names = [n for n in SCENES if n != self.last_scene or n == "idle"]
                self.play(random.choices(names, [SCENES[n][1] for n in names])[0])
            if self.steps:
                self._apply_step(self.steps.pop(0), now)
            elif self.fx or self.open_tgt < 1.0:
                # a manually played scene just ended: tidy up
                self.fx, self.open_tgt = None, 1.0

        # effects that steer the look direction
        if self.fx == "roll":
            a = now * 4.5
            self.look(math.cos(a), math.sin(a) * 0.8)

    def _blink_factor(self, now):
        if self.blink_start is None:
            return 1.0
        t = (now - self.blink_start) / self.blink_len
        if t >= 1:
            self.blink_start = None
            return 1.0
        # close fast, open slightly slower
        return max(0.04, abs(math.cos(t * math.pi)) if t < 0.5 else math.sin((t - 0.5) * math.pi))

    def _step(self, now):
        target = MOODS[self.mood]
        for k in NUMERIC:
            self.cur[k] = lerp(self.cur[k], target[k], 0.25)
        for i in range(3):
            self.cur_color[i] = lerp(self.cur_color[i], target["color"][i], 0.2)
        for i in range(2):
            self.look_cur[i] = lerp(self.look_cur[i], self.look_tgt[i], 0.35)
        # eyelids close slowly (drowsy) but snap open fast (waking up)
        self.open_cur = lerp(self.open_cur, self.open_tgt, 0.06 if self.open_tgt < self.open_cur else 0.4)

    # --- drawing ---------------------------------------------------------
    def _draw_eye(self, d, cx, cy, side, blink, now):
        """side: -1 = left eye, +1 = right eye."""
        p = self.cur
        lx = self.look_cur[0]
        # perspective: the eye on the side we look towards gets a bit bigger
        scale = 1 + 0.10 * lx * side
        w = p["w"] * scale
        h_full = p["h"] * scale * EYE_SCALE * (p["wink"] if side > 0 else 1.0)
        h = max(4, h_full * blink)
        r = min(p["r"], w / 2, h / 2)
        x0, x1 = cx - w / 2, cx + w / 2
        y0, y1 = cy - h / 2, cy + h / 2
        color = tuple(int(c) for c in self.cur_color)

        glow = tuple(int(c * 0.25) for c in color)
        if blink >= 0.3 and self.mood == "love":         # heart eyes, beating
            k = w / 2 * (1 + 0.07 * math.sin(now * 8))
            for rad, c in ((k + 4, glow), (k, color)):
                d.ellipse((cx - rad, cy - rad * 0.9, cx, cy - rad * 0.9 + rad), fill=c)
                d.ellipse((cx, cy - rad * 0.9, cx + rad, cy - rad * 0.9 + rad), fill=c)
                d.polygon([(cx - rad, cy - rad * 0.35), (cx + rad, cy - rad * 0.35), (cx, cy + rad * 0.95)], fill=c)
            return
        if blink >= 0.3 and self.mood == "dizzy":        # turning spirals
            pts = [(cx + t * 2.6 * math.cos(t * 0.55 + now * 7 * side), cy + t * 2.6 * math.sin(t * 0.55 + now * 7 * side))
                   for t in range(0, 18)]
            d.line(pts, fill=glow, width=14, joint="curve")
            d.line(pts, fill=color, width=8, joint="curve")
            return
        # soft glow outline
        _rrect(d, x0 - 4, y0 - 4, x1 + 4, y1 + 4, r + 4, glow)
        _rrect(d, x0, y0, x1, y1, r, color)
        if self.mood == "scanning" and blink >= 0.3:     # a bright line sweeping down the eye
            sy = y0 + 6 + (h - 12) * (0.5 + 0.5 * math.sin(now * 3.0))
            d.rectangle((x0 + 6, sy - 3, x1 - 6, sy + 3), fill=(220, 250, 255))

        if blink < 0.3:
            return  # lids don't matter while blinking

        # top lid (with slant: angry lowers the inner side, sad lowers the outer side)
        inner_x, outer_x = (x1, x0) if side < 0 else (x0, x1)
        top_inner = p["top"] + max(0, p["slant"])
        top_outer = p["top"] + max(0, -p["slant"])
        if top_inner > 0.01 or top_outer > 0.01:
            pad = 8
            d.polygon([
                (inner_x + pad * -side, y0 - pad), (outer_x + pad * side, y0 - pad),
                (outer_x + pad * side, y0 + h * top_outer), (inner_x + pad * -side, y0 + h * top_inner),
            ], fill=BG)

        # bottom lid: a big ellipse pushing up from below makes a happy "smile" eye
        if p["bottom"] > 0.01:
            top_y = y1 - h * p["bottom"]
            d.ellipse((x0 - w * 0.25, top_y, x1 + w * 0.25, top_y + h * 1.3), fill=BG)

    def render(self, now=None):
        now = now or time.monotonic()
        blink = self._blink_factor(now) * max(0.04, self.open_cur)
        img = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(img)
        ox = self.look_cur[0] * LOOK_X
        oy = self.look_cur[1] * LOOK_Y
        if self.fx == "bounce":
            oy -= abs(math.sin(now * 7)) * 14
        elif self.fx == "shake":
            ox += math.sin(now * 45) * 6
        elif self.fx == "nod":
            oy += math.sin(now * 9) * 10
        cy = EYE_Y + oy
        self._draw_eye(d, W / 2 - EYE_GAP / 2 + ox, cy, -1, blink, now)
        self._draw_eye(d, W / 2 + EYE_GAP / 2 + ox, cy, +1, blink, now)
        if self.mouth:
            # the mouth follows the face, but moves a bit less than the eyes
            self._draw_mouth(d, W / 2 + ox * 0.6, MOUTH_Y + oy * 0.5, now)
        return img

    def _draw_mouth(self, d, cx, cy, now):
        p = self.cur
        mw, curve, mopen, tilt = p["mw"], p["curve"], p["mopen"], p["tilt"]
        if self.open_cur < 0.35:
            # asleep: small mouth gently breathing
            mw, curve, tilt = 24, 0, 0
            mopen = 6 + 4 * math.sin(now * 2.2)
        if now < self.talk_until:
            # talking: mouth flaps open and shut
            mopen += abs(math.sin(now * 13) * math.sin(now * 7.3 + 1)) * 18
            mw = max(mw, 40)

        color = tuple(int(c) for c in self.cur_color)
        glow = tuple(int(c * 0.25) for c in color)
        inner = tuple(int(c * 0.3) for c in color)

        n = 24
        k = max(0.0, min(1.0, curve / 20)) * 0.6   # smiles open downwards (D shape)
        upper, lower = [], []
        for i in range(n + 1):
            u = -1 + 2 * i / n
            x = cx + u * mw / 2
            yc = cy + curve * (1 - u * u) - curve * 0.5 - tilt * u / 2
            # an open smile gets a flatter top edge, so it reads as a "D" grin
            yc_top = cy + curve * (1 - u * u) * (1 - 1.3 * k) - curve * 0.5 - tilt * u / 2
            o = mopen / 2 * math.sqrt(max(0.0, 1 - u * u))
            upper.append((x, yc_top - o * (1 - k)))
            lower.append((x, yc + o * (1 + k)))

        if mopen > 2.5:
            loop = upper + lower[::-1] + [upper[0]]
            d.line(loop, fill=glow, width=MOUTH_LW + 6, joint="curve")
            d.polygon(upper + lower[::-1], fill=inner)
            d.line(loop, fill=color, width=MOUTH_LW, joint="curve")
        else:
            for width, c in ((MOUTH_LW + 6, glow), (MOUTH_LW, color)):
                d.line(lower, fill=c, width=width, joint="curve")   # lower = true centre line when closed
                for (ex, ey) in (lower[0], lower[-1]):  # round ends
                    rr = width / 2
                    d.ellipse((ex - rr, ey - rr, ex + rr, ey + rr), fill=c)

    def talk(self, seconds=2.0):
        """Animate the mouth as if talking for a few seconds."""
        self.talk_until = time.monotonic() + seconds

    def frame(self):
        """Advance the animation one step and return the picture (a 320 x 240 PIL image)."""
        now = time.monotonic()
        self._auto(now)
        self._step(now)
        return self.render(now)
