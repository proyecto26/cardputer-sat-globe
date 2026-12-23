"""Satellite globe -- the GNSS satellites your Cardputer hears, drawn
around the Earth (globe view) or on the sky above you (sky view).

Data comes straight from the GNSS receiver on the Cap LoRa-1262, which
streams NMEA on UART1 (tx=13, rx=15, 115200 baud). The frozen
``GPSCap`` driver is not used: it drains that UART itself and throws
away the per-satellite GSV sentences this app is built on. The LoRa
radio on the same cap is never touched; nothing is transmitted.

What is measured and what is assumed:

- Sky view is exactly what the receiver reports: azimuth, elevation
  and signal strength per satellite.
- Globe view is derived. The line of sight (azimuth/elevation) from
  your position is intersected with a nominal circular orbit for the
  satellite's constellation, which gives the point of the Earth the
  satellite is over. Distances are NOT to scale on screen: real orbits
  are about four Earth radii out, which would shrink the Earth to a
  dot on a 96 px tall drawing area, so satellites are drawn along
  their true direction at a compressed height.

The International Space Station is fetched over WiFi every 10 s from
api.open-notify.org (plain HTTP, no TLS: the board has no heap left
for it next to the canvas). It is drawn on the globe with its last
6 minutes of ground track, on the sky view when it is above your
horizon, and a tone plays when it rises above 10 degrees. Its height
is taken as a fixed 420 km over a spherical Earth.

Keys: V or Space toggles the view; , and / rotate the globe, ; and .
tilt it, C recentres on you, I on the ISS; Q or ESC returns to the
launcher.
"""

import gc
import math
import time
from array import array

import M5
import machine
from hardware import MatrixKeyboard
from machine import UART

from iss_feed import _ISS_ALT_KM, _ISS_BACKOFF_MS, IssFeed, look_angles

_BLACK = 0x000000
_ORANGE = 0xCC785C
_CREAM = 0xF0EEE6
_DARK = 0x1F1F1F
_GRAY_MID = 0x777777
_GRAY_DIM = 0x444444
_GREEN = 0x6FCF73
_RED = 0xE0605A
_GRID = 0x2F4A66
_LIMB = 0x5A7FA6

_LCD = M5.Lcd
_W = 240
_H = 135
_TOP = 21  # first row under the header hairline
_CW = 132  # drawing area (canvas) size
_CH = 96
_CX = 66
_CY = 48
_GLOBE_R = 22
_SKY_R = 44
_PANEL_X = 138
_ROW_H = 15  # DejaVu9 glyphs are 13 px tall with descenders

_UART_ID = 1
_UART_TX = 13
_UART_RX = 15
_UART_BAUD = 115200

_SAT_TTL_MS = 5000
_USED_TTL_MS = 3000
_NO_DATA_MS = 5000
_REFRESH_MS = 1000
# Redraw this often even with no new data, so lost satellites and a
# silent receiver show up on screen.
_IDLE_REDRAW_MS = 2000

_R_KM = 6371.0
# Nominal orbit radius from the Earth's centre, per constellation.
_ORBIT_KM = {
    "GP": 26560.0,
    "GL": 25510.0,
    "GA": 29600.0,
    "BD": 27906.0,
    "GQ": 42164.0,
}
_HIGH_KM = 42164.0
# BeiDou satellites in geostationary or inclined geosynchronous orbit.
# PRN assignments change over time (several were moved to MEO
# satellites in 2026); this table is a best effort, and a wrong entry
# only shifts where that one satellite is drawn on the globe.
_BD_HIGH = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 16, 59, 60, 61, 62, 63)
# Seconds-apart reports are separate measurements; reports closer than
# this are the same epoch repeated for another signal of the satellite.
_SAME_EPOCH_MS = 500
# System heap to leave free after allocating the drawing canvas.
_HEAP_RESERVE = 12000
_GSA_SYSTEM = {"1": "GP", "2": "GL", "3": "GA", "4": "BD", "5": "GQ"}
_COLOR = {
    "GP": 0x6FCF73,
    "GL": 0x5AC8FA,
    "GA": 0xF2C94C,
    "BD": 0xE0605A,
    "GQ": 0xB48EF0,
}
_LEGEND = (("GP", "GPS"), ("GL", "GLONASS"), ("GA", "Galileo"), ("BD", "BeiDou"))

_ISS_RISE_DEG = 10.0
_ISS_VIS_K = 1.12  # drawn height on the globe, not to scale
_ISS_TUNE = ((1319, 90), (1568, 90), (2093, 160))

_ticks_diff = getattr(time, "ticks_diff", lambda a, b: a - b)


# ---------------------------------------------------------------- NMEA

def checksum_ok(line):
    """True when ``line`` is ``$...*hh`` and hh is the XOR of the body."""
    if not line or line[0] != "$":
        return False
    star = line.rfind("*")
    if star < 1 or len(line) < star + 3:
        return False
    c = 0
    for ch in line[1:star]:
        c ^= ord(ch)
    try:
        return c == int(line[star + 1:star + 3], 16)
    except ValueError:
        return False


def _nmea_degrees(value, hemi, deg_digits):
    deg = float(value[:deg_digits]) + float(value[deg_digits:]) / 60.0
    if hemi in ("S", "W"):
        deg = -deg
    return deg


class Nav:
    """Receiver state built from GSV / GSA / GGA sentences."""

    def __init__(self):
        self.sats = {}  # (talker, prn) -> [elevation, azimuth, snr, tick]
        self.used = {}  # (talker, prn) -> tick it was last listed in a GSA
        self.lat = None
        self.lon = None
        self.quality = 0
        self.last_rx = None
        self.dirty = False

    def feed(self, line, now):
        """Take one NMEA line. Returns True if it was valid."""
        if not checksum_ok(line):
            return False
        f = line[1:line.rfind("*")].split(",")
        tag = f[0]
        if len(tag) != 5:
            return False
        talker = "BD" if tag[:2] == "GB" else tag[:2]
        kind = tag[2:]
        try:
            if kind == "GSV":
                self._gsv(talker, f, now)
            elif kind == "GSA":
                self._gsa(talker, f, now)
            elif kind == "GGA":
                self._gga(f)
            else:
                self.last_rx = now
                return True
        except (ValueError, IndexError):
            return False
        self.last_rx = now
        self.dirty = True
        return True

    def _gsv(self, talker, f, now):
        if talker not in _ORBIT_KM:
            return
        n = (len(f) - 4) // 4  # a single leftover field is the signal ID
        for i in range(n):
            b = 4 + 4 * i
            if not f[b]:
                continue
            prn = int(f[b])
            el = az = None
            if f[b + 1] and f[b + 2]:
                el = int(float(f[b + 1]))
                az = int(float(f[b + 2]))
            snr = int(float(f[b + 3])) if f[b + 3] else 0
            key = (talker, prn)
            old = self.sats.get(key)
            if old is not None and _ticks_diff(now, old[3]) < _SAME_EPOCH_MS:
                # Same satellite reported again in this epoch for
                # another signal: keep the best of both. Older values
                # are replaced, so a lost signal drops back to 0.
                if old[2] > snr:
                    snr = old[2]
                if el is None:
                    el = old[0]
                    az = old[1]
            self.sats[key] = [el, az, snr, now]

    def _gsa(self, talker, f, now):
        system = _GSA_SYSTEM.get(f[18]) if len(f) > 18 else None
        if system is None and talker != "GN":
            system = talker
        for p in f[3:15]:
            if not p:
                continue
            prn = int(p)
            t = system
            if t is None:
                if 1 <= prn <= 32:
                    t = "GP"
                elif 65 <= prn <= 96:
                    t = "GL"
            if t is None:
                for key in self.sats:
                    if key[1] == prn:
                        self.used[key] = now
            else:
                self.used[(t, prn)] = now

    def _gga(self, f):
        self.quality = int(f[6]) if f[6] else 0
        if self.quality > 0 and f[2] and f[4]:
            self.lat = _nmea_degrees(f[2], f[3], 2)
            self.lon = _nmea_degrees(f[4], f[5], 3)

    def expire(self, now):
        for d, ttl in ((self.sats, _SAT_TTL_MS), (self.used, _USED_TTL_MS)):
            stale = None
            for key in d:
                v = d[key]
                tick = v[3] if d is self.sats else v
                if _ticks_diff(now, tick) > ttl:
                    if stale is None:
                        stale = []
                    stale.append(key)
            if stale:
                self.dirty = True
                for key in stale:
                    del d[key]

    def is_used(self, key):
        return key in self.used

    def has_fix(self):
        return self.quality > 0 and self.lat is not None

    def counts(self):
        """(used, in view) over everything the receiver lists."""
        used = 0
        for key in self.sats:
            if key in self.used:
                used += 1
        return used, len(self.sats)


# ------------------------------------------------------------ geometry

def orbit_km(talker, prn):
    if talker == "BD" and prn in _BD_HIGH:
        return _HIGH_KM
    if talker == "GP" and prn > 32:
        return _HIGH_KM  # SBAS augmentation satellites are geostationary
    return _ORBIT_KM.get(talker, 26560.0)


def sat_direction(lat, lon, az, el, r_km):
    """Geocentric unit vector (x, y, z) and distance in km of a
    satellite seen at ``az``/``el`` degrees from ``lat``/``lon``,
    assuming it sits on a sphere of radius ``r_km``. Spherical Earth;
    x points at 0N 0E, y at 0N 90E, z at the north pole."""
    p = math.radians(lat)
    l = math.radians(lon)
    a = math.radians(az)
    e = math.radians(el)
    sp = math.sin(p)
    cp = math.cos(p)
    sl = math.sin(l)
    cl = math.cos(l)
    ce = math.cos(e)
    se = math.sin(e)
    rho = -_R_KM * se + math.sqrt(r_km * r_km - _R_KM * _R_KM * ce * ce)
    east = rho * ce * math.sin(a)
    north = rho * ce * math.cos(a)
    up = _R_KM + rho * se
    x = -east * sl - north * sp * cl + up * cp * cl
    y = east * cl - north * sp * sl + up * cp * sl
    z = north * cp + up * sp
    d = math.sqrt(x * x + y * y + z * z)
    return x / d, y / d, z / d, d


def unit_from_latlon(lat, lon):
    p = math.radians(lat)
    l = math.radians(lon)
    return math.cos(p) * math.cos(l), math.cos(p) * math.sin(l), math.sin(p)


def view_matrix(vlon, vlat):
    l = math.radians(vlon)
    t = math.radians(vlat)
    return math.cos(l), math.sin(l), math.cos(t), math.sin(t)


def project(v, m):
    """Orthographic view of unit vector ``v``: (right, up, depth), all
    in Earth radii; depth > 0 is the side facing the viewer."""
    cl, sl, ct, st = m
    x1 = v[0] * cl + v[1] * sl
    y1 = -v[0] * sl + v[1] * cl
    return y1, -x1 * st + v[2] * ct, x1 * ct + v[2] * st


def build_mesh():
    """Meridians and parallels every 30 degrees as flat float arrays."""
    pts = array("f")
    lines = []
    for lon in range(0, 360, 30):
        start = len(pts) // 3
        for lat in range(-90, 91, 15):
            for c in unit_from_latlon(lat, lon):
                pts.append(c)
        lines.append((start, 13))
    for lat in (-60, -30, 0, 30, 60):
        start = len(pts) // 3
        for lon in range(0, 361, 20):
            for c in unit_from_latlon(lat, lon):
                pts.append(c)
        lines.append((start, 19))
    return pts, lines


# ----------------------------------------------------------------- ISS
# Fetching and geometry live in iss_feed.py.

def iss_row(feed, nav, now):
    """Panel text and colour for the ISS."""
    if feed.lat is None:
        return "ISS " + (feed.error or "loading"), _GRAY_MID
    if not feed.fresh(now):
        return "ISS stale", _GRAY_MID
    if not nav.has_fix():
        return "ISS {} {}".format(
            _fmt_coord1(feed.lat, "N", "S"), _fmt_coord1(feed.lon, "E", "W")
        ), _CREAM
    az, el, rng = look_angles(nav.lat, nav.lon, feed.lat, feed.lon, _ISS_ALT_KM)
    if el > 0:
        return "ISS UP el {}".format(int(el + 0.5)), _ORANGE
    return "ISS {} km".format(int(rng + 0.5)), _CREAM


def _fmt_coord1(value, pos, neg):
    return "{:.1f}{}".format(abs(value), pos if value >= 0 else neg)


# ------------------------------------------------------------- drawing

class _Direct:
    """Stand-in for a canvas that draws straight on the LCD. Used only
    if the off-screen canvas cannot be allocated; it flickers."""

    def fillScreen(self, col):
        _LCD.fillRect(0, _TOP, _CW, _CH, col)

    def drawLine(self, x0, y0, x1, y1, col):
        _LCD.drawLine(x0, y0 + _TOP, x1, y1 + _TOP, col)

    def drawCircle(self, x, y, r, col):
        _LCD.drawCircle(x, y + _TOP, r, col)

    def fillCircle(self, x, y, r, col):
        _LCD.fillCircle(x, y + _TOP, r, col)

    def fillRect(self, x, y, w, h, col):
        _LCD.fillRect(x, y + _TOP, w, h, col)

    def drawRect(self, x, y, w, h, col):
        _LCD.drawRect(x, y + _TOP, w, h, col)

    def drawPixel(self, x, y, col):
        _LCD.drawPixel(x, y + _TOP, col)

    def setTextColor(self, fg, bg):
        _LCD.setTextColor(fg, bg)

    def drawString(self, s, x, y):
        _LCD.drawString(s, x, y + _TOP)

    def push(self, x, y):
        pass

    def delete(self):
        pass


def _sys_heap_free():
    try:
        import esp32
        return sum(r[1] for r in esp32.idf_heap_info(esp32.HEAP_DATA))
    except Exception as e:
        print("globe: heap info unavailable:", e)
        return 1 << 30


def _free_bluetooth():
    """The launcher starts Bluetooth for Claude Buddy. This app does
    not use it, and stopping it returns about 60 KB of system heap,
    which is the difference between a flicker-free canvas and none
    once WiFi is connected. Leaving the app reboots the device, which
    brings Bluetooth back."""
    try:
        import bluetooth
        ble = bluetooth.BLE()
        if ble.active():
            ble.active(False)
            time.sleep_ms(200)
    except Exception as e:
        print("globe: bluetooth stop warning:", e)


def _make_canvas():
    """Off-screen drawing area. The board has no PSRAM and the system
    heap is shared with MicroPython, so fall back from 16-bit colour to
    8-bit, and finally to drawing straight on the LCD."""
    for bpp in (16, 8):
        if _sys_heap_free() < _CW * _CH * bpp // 8 + _HEAP_RESERVE:
            print("globe: not enough heap for", bpp, "bit canvas")
            continue
        try:
            c = _LCD.newCanvas(_CW, _CH, bpp, False)
        except Exception as e:
            print("globe: no", bpp, "bit canvas:", e)
            continue
        try:
            c.setFont(_LCD.FONTS.DejaVu9)
        except Exception as e:
            print("globe: canvas font fallback:", e)
        return c
    return _Direct()


def _dot(c, x, y, col, used, snr):
    if snr <= 0:
        c.drawCircle(x, y, 2, col)
    elif used:
        c.fillCircle(x, y, 3, col)
    else:
        c.fillCircle(x, y, 2, col)


def _note(c, text):
    c.setTextColor(_GRAY_MID, _BLACK)
    # DejaVu9 is 13 px tall with descenders: start 14 px above the
    # canvas bottom so nothing spills into the key-hint bar below.
    c.drawString(text, 2, _CH - 14)


def _iss_marker(c, x, y):
    c.drawRect(x - 3, y - 3, 7, 7, _ORANGE)
    c.fillRect(x - 2, y - 2, 5, 5, _CREAM)


def draw_iss_globe(c, m, feed, now):
    """The ISS and its ground track on the globe, unless hidden by the
    Earth. Drawn on whatever the globe is centred on."""
    if feed.lat is None:
        return
    t = feed.trail
    for i in range(0, len(t) - 2, 2):
        right, up, depth = project(unit_from_latlon(t[i], t[i + 1]), m)
        right *= _ISS_VIS_K
        up *= _ISS_VIS_K
        if depth < 0 and right * right + up * up < 1.0:
            continue
        c.drawPixel(int(_CX + right * _GLOBE_R), int(_CY - up * _GLOBE_R), _ORANGE)
    right, up, depth = project(unit_from_latlon(feed.lat, feed.lon), m)
    right *= _ISS_VIS_K
    up *= _ISS_VIS_K
    if depth < 0 and right * right + up * up < 1.0:
        return
    sx = int(_CX + right * _GLOBE_R)
    sy = int(_CY - up * _GLOBE_R)
    _iss_marker(c, sx, sy)
    c.setTextColor(_CREAM if feed.fresh(now) else _GRAY_MID, _BLACK)
    c.drawString("ISS", sx + 5, sy - 12)


def draw_globe(c, mesh, nav, vlon, vlat, feed=None, now=0):
    c.fillScreen(_BLACK)
    m = view_matrix(vlon, vlat)
    cl, sl, ct, st = m
    pts, lines = mesh
    for start, n in lines:
        px = None
        py = 0
        for i in range(3 * start, 3 * (start + n), 3):
            x = pts[i]
            y = pts[i + 1]
            z = pts[i + 2]
            x1 = x * cl + y * sl
            if x1 * ct + z * st > 0:
                sx = int(_CX + (y * cl - x * sl) * _GLOBE_R)
                sy = int(_CY - (z * ct - x1 * st) * _GLOBE_R)
                if px is not None:
                    c.drawLine(px, py, sx, sy, _GRID)
                px = sx
                py = sy
            else:
                px = None
    c.drawCircle(_CX, _CY, _GLOBE_R, _LIMB)
    if feed is not None:
        draw_iss_globe(c, m, feed, now)

    if nav.lat is None:
        _note(c, "waiting for fix")
        return

    ox, oy, od = project(unit_from_latlon(nav.lat, nav.lon), m)
    obs_front = od > 0
    osx = int(_CX + ox * _GLOBE_R)
    osy = int(_CY - oy * _GLOBE_R)

    for key in nav.sats:
        s = nav.sats[key]
        if s[0] is None:
            continue
        r_km = orbit_km(key[0], key[1])
        v = sat_direction(nav.lat, nav.lon, s[1], s[0], r_km)
        k = 2.15 if r_km > 40000.0 else 1.9
        right, up, depth = project(v, m)
        right *= k
        up *= k
        behind = depth < 0
        if behind and right * right + up * up < 1.0:
            continue  # hidden by the Earth
        sx = int(_CX + right * _GLOBE_R)
        sy = int(_CY - up * _GLOBE_R)
        used = nav.is_used(key)
        col = _COLOR.get(key[0], _CREAM)
        if behind:
            c.drawCircle(sx, sy, 2, _GRAY_DIM)
            continue
        if used and obs_front:
            c.drawLine(osx, osy, sx, sy, _GRAY_DIM)
        _dot(c, sx, sy, col, used, s[2])

    if obs_front:
        c.drawLine(osx - 3, osy, osx + 3, osy, _CREAM)
        c.drawLine(osx, osy - 3, osx, osy + 3, _CREAM)


def draw_sky(c, nav, feed=None, now=0):
    c.fillScreen(_BLACK)
    for r in (_SKY_R, _SKY_R * 2 // 3, _SKY_R // 3):
        c.drawCircle(_CX, _CY, r, _GRID)
    c.drawLine(_CX - _SKY_R, _CY, _CX + _SKY_R, _CY, _GRID)
    c.drawLine(_CX, _CY - _SKY_R, _CX, _CY + _SKY_R, _GRID)
    c.setTextColor(_GRAY_MID, _BLACK)
    c.drawString("N", _CX + 3, 0)
    c.drawString("E", _CX + _SKY_R + 3, _CY - 4)
    c.drawString("W", _CX - _SKY_R - 10, _CY - 4)
    for key in nav.sats:
        s = nav.sats[key]
        if s[0] is None:
            continue
        el = s[0]
        if el < 0:
            el = 0
        r = (90 - el) * _SKY_R / 90.0
        a = math.radians(s[1])
        sx = int(_CX + r * math.sin(a))
        sy = int(_CY - r * math.cos(a))
        _dot(c, sx, sy, _COLOR.get(key[0], _CREAM), nav.is_used(key), s[2])
    if feed is None or feed.lat is None or not feed.fresh(now) or not nav.has_fix():
        return
    az, el, rng = look_angles(nav.lat, nav.lon, feed.lat, feed.lon, _ISS_ALT_KM)
    if el <= 0:
        return
    r = (90 - el) * _SKY_R / 90.0
    a = math.radians(az)
    sx = int(_CX + r * math.sin(a))
    sy = int(_CY - r * math.cos(a))
    _iss_marker(c, sx, sy)
    c.setTextColor(_CREAM, _BLACK)
    c.drawString("ISS", sx + 5, sy - 12)


def _set_font():
    try:
        _LCD.setFont(_LCD.FONTS.DejaVu9)
    except Exception as e:
        print("globe: setFont fallback:", e)


def _draw_chrome():
    _LCD.fillScreen(_BLACK)
    _LCD.fillRect(0, 0, _W, 20, _DARK)
    _LCD.fillRect(0, 20, _W, 1, _ORANGE)
    _LCD.setTextSize(1)
    _LCD.fillRect(0, _H - 18, _W, 18, _DARK)
    _LCD.setTextColor(_GRAY_MID, _DARK)
    hint = "V view ,/ turn ;. tilt I iss Q"
    _LCD.drawString(hint, (_W - _LCD.textWidth(hint)) // 2, _H - 14)


def _fmt_coord(value, pos, neg):
    if value is None:
        return "--"
    return "{:.2f}{}".format(abs(value), pos if value >= 0 else neg)


def panel_rows(nav, globe_view, feed=None, now=0):
    """Text rows for the right-hand panel: list of (text, colour). The
    used/seen satellite count lives in the header status."""
    per = {}
    for key in nav.sats:
        per[key[0]] = per.get(key[0], 0) + 1
    if nav.lat is None:
        where = "no position yet"
    else:
        where = "{} {}".format(
            _fmt_coord(nav.lat, "N", "S"), _fmt_coord(nav.lon, "E", "W")
        )
    if feed is None:
        used, seen = nav.counts()
        first = ("used {} of {}".format(used, seen), _CREAM)
    else:
        first = iss_row(feed, nav, now)
    rows = [first, (where, _CREAM)]
    for talker, name in _LEGEND:
        rows.append(("{} {}".format(name, per.get(talker, 0)), _COLOR[talker]))
    return rows


def _draw_panel(rows, cache):
    _LCD.setTextSize(1)
    for i in range(len(rows)):
        if i < len(cache) and cache[i] == rows[i]:
            continue
        y = _TOP + 2 + i * _ROW_H
        _LCD.fillRect(_PANEL_X, y, _W - _PANEL_X, _ROW_H, _BLACK)
        _LCD.setTextColor(rows[i][1], _BLACK)
        _LCD.drawString(rows[i][0], _PANEL_X, y + 1)
    return rows


def _draw_header(title, status, color):
    _LCD.fillRect(0, 0, _W, 20, _DARK)
    _LCD.setTextSize(1)
    _LCD.setTextColor(_ORANGE, _DARK)
    _LCD.drawString(title, 6, 5)
    _LCD.setTextColor(color, _DARK)
    _LCD.drawString(status, _W - 6 - _LCD.textWidth(status), 5)


def _key_char(k):
    """MatrixKeyboard value -> lower-case char, 'ESC', or None."""
    if k is None:
        return None
    if isinstance(k, int):
        if k == 0x1B:
            return "ESC"
        if 0x20 <= k <= 0x7E:
            return chr(k).lower()
        return None
    if isinstance(k, str) and k:
        return k[0].lower()
    return None


def _wifi_checker():
    """Function returning whether WiFi is connected (False if the
    network module is missing). The launcher owns the connection; this
    app never connects or disconnects."""
    try:
        import network
        sta = network.WLAN(network.STA_IF)
        return sta.isconnected
    except Exception as e:
        print("globe: no network module:", e)
        return lambda: False


def _play_rise():
    try:
        spk = M5.Speaker
        for freq, ms in _ISS_TUNE:
            spk.tone(freq, ms)
            time.sleep_ms(ms + 20)
    except Exception as e:
        print("globe: speaker warning:", e)


def read_lines(uart, buf):
    """Append pending UART bytes to ``buf``; return (lines, rest)."""
    data = uart.read()
    if data:
        buf += data
    lines = []
    while True:
        i = buf.find(b"\n")
        if i < 0:
            break
        try:
            lines.append(bytes(buf[:i]).decode().strip())
        except Exception:
            pass
        buf = buf[i + 1:]
    if len(buf) > 512:
        buf = b""
    return lines, buf


def run():
    _set_font()
    _draw_chrome()

    kb = MatrixKeyboard()
    time.sleep_ms(400)

    uart = None
    canvas = None
    feed = None
    try:
        _free_bluetooth()
        # UART first: its driver needs system heap that a canvas
        # allocated earlier would have taken.
        gc.collect()
        uart = UART(_UART_ID, baudrate=_UART_BAUD, tx=_UART_TX, rx=_UART_RX, rxbuf=2048)
        # Mesh before canvas: MicroPython grows its own heap out of the
        # same system heap, so let it settle before measuring what is
        # left for the canvas.
        mesh = build_mesh()
        nav = Nav()
        feed = IssFeed()
        wifi_ok = _wifi_checker()
        rise_armed = True
        gc.collect()
        canvas = _make_canvas()
        buf = b""
        globe_view = True
        vlon = 0.0
        vlat = 0.0
        follow = "me"  # keep the globe centred on: "me", "iss" or None
        cache = []
        started = time.ticks_ms()
        last_draw = time.ticks_add(started, -_REFRESH_MS)
        force = True

        while True:
            now = time.ticks_ms()
            kb.tick()
            k = _key_char(kb.get_key())
            if k in ("q", "ESC"):
                return
            if k in ("v", " "):
                globe_view = not globe_view
                force = True
            elif k == ",":
                vlon -= 15.0
                follow = None
                force = True
            elif k == "/":
                vlon += 15.0
                follow = None
                force = True
            elif k == ";":
                vlat = min(75.0, vlat + 15.0)
                follow = None
                force = True
            elif k == ".":
                vlat = max(-75.0, vlat - 15.0)
                follow = None
                force = True
            elif k == "c":
                follow = "me"
                force = True
            elif k == "i":
                follow = "iss"
                globe_view = True
                force = True

            lines, buf = read_lines(uart, buf)
            for line in lines:
                nav.feed(line, now)

            try:
                feed.step(now, wifi_ok())
            except Exception as e:
                # The ISS is an extra: never let it take the globe down.
                print("globe: iss step error:", repr(e))
                feed.close()
                feed.next_tick = time.ticks_add(now, _ISS_BACKOFF_MS)
            if feed.dirty:
                feed.dirty = False
                nav.dirty = True
                if nav.has_fix() and feed.fresh(now):
                    el = look_angles(nav.lat, nav.lon, feed.lat, feed.lon, _ISS_ALT_KM)[1]
                    if el > _ISS_RISE_DEG and rise_armed:
                        rise_armed = False
                        _play_rise()
                    elif el < 0:
                        rise_armed = True

            due = nav.dirty and time.ticks_diff(now, last_draw) >= _REFRESH_MS
            idle = time.ticks_diff(now, last_draw) >= _IDLE_REDRAW_MS
            if force or due or idle:
                nav.expire(now)
                target = follow
                if target == "me" and nav.lat is None:
                    target = "iss"  # nothing to centre on yet but the ISS
                if target == "me":
                    vlon = nav.lon
                    vlat = max(-75.0, min(75.0, nav.lat))
                elif target == "iss" and feed.lat is not None:
                    vlon = feed.lon
                    vlat = max(-75.0, min(75.0, feed.lat))
                silent = time.ticks_diff(
                    now, nav.last_rx if nav.last_rx is not None else started
                ) > _NO_DATA_MS
                if silent:
                    status, color = "no GPS data", _RED
                elif nav.has_fix():
                    used, seen = nav.counts()
                    status, color = "FIX {}/{}".format(used, seen), _GREEN
                else:
                    status, color = "searching", _ORANGE
                _draw_header(
                    "Globe (not to scale)" if globe_view else "Sky (north up)",
                    status,
                    color,
                )
                if globe_view:
                    draw_globe(canvas, mesh, nav, vlon, vlat, feed, now)
                else:
                    draw_sky(canvas, nav, feed, now)
                if silent:
                    _note(canvas, "is the LoRa cap on?")
                canvas.push(0, _TOP)
                cache = _draw_panel(panel_rows(nav, globe_view, feed, now), cache)
                nav.dirty = False
                force = False
                last_draw = now
                gc.collect()

            time.sleep_ms(40)
    except Exception as e:
        # Show the failure instead of silently bouncing to the menu.
        print("globe: fatal:", repr(e))
        try:
            _draw_header("Globe", "error", _RED)
            _LCD.fillRect(0, _TOP, _W, _CH, _BLACK)
            _LCD.setTextColor(_CREAM, _BLACK)
            _LCD.drawString(repr(e)[:38], 6, _TOP + 30)
            time.sleep_ms(4000)
        except Exception as e2:
            print("globe: error screen warning:", e2)
    finally:
        if feed is not None:
            feed.close()
        if uart is not None:
            try:
                uart.deinit()
            except Exception as e:
                print("globe: uart deinit warning:", e)
        if canvas is not None:
            try:
                canvas.delete()
            except Exception as e:
                print("globe: canvas delete warning:", e)
        try:
            _LCD.fillScreen(_BLACK)
        except Exception as e:
            print("globe: clear warning:", e)
        time.sleep_ms(200)
        machine.reset()


run()
