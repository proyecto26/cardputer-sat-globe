# /// script
# requires-python = ">=3.10"
# dependencies = ["pillow>=10", "matplotlib"]
# ///
"""Draw the README animation with the app's own code on a simulated screen.

    uv run tools/render.py          # writes docs/globe.gif

The satellites, the position (Greenwich) and the ISS pass are made up. It is
also a quick way to see a layout change without the device: the font is the
same DejaVu Sans, scaled to the text widths measured on the Cardputer.
"""

import math
import random
import sys
import types
from pathlib import Path

import matplotlib
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
SCALE = 3
FONT = ImageFont.truetype(str(Path(matplotlib.get_data_path(), "fonts/ttf/DejaVuSans.ttf")), 11)


def rgb(c):
    return (c >> 16 & 255, c >> 8 & 255, c & 255)


class Screen:
    """The part of M5GFX that the app uses."""

    FONTS = types.SimpleNamespace(DejaVu9=0)

    def __init__(self, w, h, parent=None):
        self.im = Image.new("RGB", (w, h))
        self.d = ImageDraw.Draw(self.im)
        self.d.fontmode = "1"
        self.parent, self.fg, self.bg = parent, (255,) * 3, (0,) * 3

    def fillScreen(self, c):
        self.im.paste(rgb(c), (0, 0, *self.im.size))

    def fillRect(self, x, y, w, h, c):
        self.d.rectangle((x, y, x + w - 1, y + h - 1), fill=rgb(c))

    def drawRect(self, x, y, w, h, c):
        self.d.rectangle((x, y, x + w - 1, y + h - 1), outline=rgb(c))

    def drawLine(self, x0, y0, x1, y1, c):
        self.d.line((x0, y0, x1, y1), fill=rgb(c))

    def drawPixel(self, x, y, c):
        self.d.point((x, y), fill=rgb(c))

    def drawCircle(self, x, y, r, c):
        self.d.ellipse((x - r, y - r, x + r, y + r), outline=rgb(c))

    def fillCircle(self, x, y, r, c):
        self.d.ellipse((x - r, y - r, x + r, y + r), fill=rgb(c))

    def setTextColor(self, fg, bg):
        self.fg, self.bg = rgb(fg), rgb(bg)

    def setFont(self, f):
        pass

    setTextSize = setFont

    def textWidth(self, s):
        return round(FONT.getlength(s))

    def drawString(self, s, x, y):
        self.d.rectangle((x, y, x + self.textWidth(s) - 1, y + 12), fill=self.bg)
        self.d.text((x, y), s, font=FONT, fill=self.fg)

    def push(self, x, y):
        self.parent.im.paste(self.im, (x, y))


def load_app(lcd):
    sys.modules["M5"] = types.SimpleNamespace(Lcd=lcd)
    sys.modules["machine"] = types.SimpleNamespace(UART=None)
    sys.modules["hardware"] = types.SimpleNamespace(MatrixKeyboard=None)
    sys.path.insert(0, str(ROOT / "src"))
    src = (ROOT / "src" / "sat_globe_app.py").read_text(encoding="utf-8")
    app = types.ModuleType("sat_globe_app")
    exec(compile(src[: src.rfind("run()")], "sat_globe_app.py", "exec"), app.__dict__)
    return app


def sky(app, lat, lon):
    """Satellites above the horizon of lat/lon: {key: [el, az, snr, tick]}."""
    rnd, out = random.Random(26), {}
    for talker, total, km in (("GP", 31, 26560.0), ("GL", 24, 25510.0), ("GA", 26, 29600.0), ("BD", 26, 27906.0)):
        for i in range(total):
            slat = math.degrees(math.asin(rnd.uniform(-0.82, 0.82)))
            az, el, _ = app.look_angles(lat, lon, slat, rnd.uniform(-180, 180), km - 6371.0)
            if el > 5:
                snr = 0 if rnd.random() < 0.15 else round(18 + el / 4 + rnd.uniform(-4, 6))
                out[(talker, i + 1 + (64 if talker == "GL" else 0 if talker != "BD" else 18))] = [round(el), round(az), snr, 0]
    return out


def iss_at(minutes):
    """A circular 51.6 degree orbit, 92.7 minutes a turn."""
    u, inc = math.radians(70 + minutes * 360 / 92.7), math.radians(51.6)
    lat = math.degrees(math.asin(math.sin(inc) * math.sin(u)))
    lon = math.degrees(math.atan2(math.cos(inc) * math.sin(u), math.cos(u))) - minutes / 4 - 82
    return lat, (lon + 180) % 360 - 180


def main():
    lcd = Screen(240, 135)
    app = load_app(lcd)
    lat, lon = 51.48, 0.0
    nav, feed, mesh = app.Nav(), app.IssFeed(), app.build_mesh()
    nav.lat, nav.lon, nav.quality, nav.sats = lat, lon, 1, sky(app, lat, lon)
    nav.used = {k: 0 for k, s in nav.sats.items() if s[2] > 24}
    canvas = Screen(app._CW, app._CH, lcd)
    cache = []

    def frame(globe, vlon, vlat):
        nonlocal cache
        used, seen = nav.counts()
        app._draw_header("Globe (not to scale)" if globe else "Sky (north up)", "FIX {}/{}".format(used, seen), app._GREEN)
        if globe:
            app.draw_globe(canvas, mesh, nav, vlon, vlat, feed, 0)
        else:
            app.draw_sky(canvas, nav, feed, 0)
        canvas.push(0, app._TOP)
        cache = app._draw_panel(app.panel_rows(nav, globe, feed, 0), cache)
        return lcd.im.resize((lcd.im.width * SCALE, lcd.im.height * SCALE), Image.NEAREST)

    app._draw_chrome()
    ts = 0
    for k in range(36):  # the last 6 minutes of track
        ts += 1
        feed.accept((*iss_at(-6 + k / 6), ts), 0)
    frames, docs = [], ROOT / "docs"
    docs.mkdir(exist_ok=True)
    n = 36
    for k in range(n):  # one full turn, then the sky view
        ts += 1
        feed.accept((*iss_at(k / 12), ts), 0)
        frames.append(frame(True, lon + 360 * k / n, 25))
    for k in range(14):
        ts += 1
        feed.accept((*iss_at(n / 12 + k / 6), ts), 0)
        frames.append(frame(False, 0, 0))
    frames = [f.quantize(64) for f in frames]
    frames[0].save(docs / "globe.gif", save_all=True, append_images=frames[1:], duration=[140] * n + [260] * 14, loop=0, optimize=True)
    print("docs/globe.gif", (docs / "globe.gif").stat().st_size, "bytes")


if __name__ == "__main__":
    main()
