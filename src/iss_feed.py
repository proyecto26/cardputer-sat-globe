"""ISS position over WiFi from api.open-notify.org, fetched without
blocking the caller's loop, plus the look-angle geometry. Used by
sat_globe_app.py."""

import json
import math
import select
import socket
import time
from array import array

_R_KM = 6371.0
_ISS_HOST = "api.open-notify.org"
_ISS_REQ = (
    b"GET /iss-now.json HTTP/1.0\r\nHost: api.open-notify.org\r\n"
    b"Connection: close\r\n\r\n"
)
_ISS_EVERY_MS = 10000
_ISS_BACKOFF_MS = 30000
# The whole request (connect, send, read) must finish within this. It
# runs non-blocking, so the screen and the GPS keep going meanwhile;
# open-notify sometimes takes several seconds just to accept the
# connection.
_ISS_DEADLINE_MS = 8000
_ISS_DNS_RETRY_MS = 60000
# A position whose server timestamp has not advanced for this long is
# shown as stale and drives no distance, elevation or alert.
_ISS_STALE_MS = 60000
_ISS_MAX_REPLY = 1500
_ISS_ALT_KM = 420.0
_ISS_TRAIL = 36  # positions kept for the ground track (6 min)

_ticks_diff = getattr(time, "ticks_diff", lambda a, b: a - b)
_ticks_add = getattr(time, "ticks_add", lambda a, b: a + b)


def unit_from_latlon(lat, lon):
    p = math.radians(lat)
    l = math.radians(lon)
    return math.cos(p) * math.cos(l), math.cos(p) * math.sin(l), math.sin(p)


def parse_iss_reply(data):
    """(lat, lon, timestamp) from a raw HTTP reply, or None if it is
    not a well-formed, successful open-notify answer."""
    head_end = data.find(b"\r\n\r\n")
    if head_end < 0:
        return None
    status = data[:data.find(b"\r\n")]
    if b" 200 " not in status + b" ":
        return None
    try:
        j = json.loads(data[head_end + 4:])
        if j.get("message") != "success":
            return None
        pos = j["iss_position"]
        lat = float(pos["latitude"])
        lon = float(pos["longitude"])
        ts = int(j["timestamp"])
    except (ValueError, KeyError, TypeError, AttributeError):
        return None
    # Range checks also reject NaN and infinities.
    if not (-90.0 <= lat <= 90.0) or not (-180.0 <= lon <= 180.0) or ts <= 0:
        return None
    return lat, lon, ts


def look_angles(olat, olon, slat, slon, alt_km):
    """Azimuth and elevation in degrees, and slant range in km, of a
    point ``alt_km`` above ``slat``/``slon`` seen from ``olat``/``olon``
    on a spherical Earth. Elevation is signed: +90 overhead, negative
    below the horizon."""
    ox, oy, oz = unit_from_latlon(olat, olon)
    sx, sy, sz = unit_from_latlon(slat, slon)
    r = _R_KM + alt_km
    dx = sx * r - ox * _R_KM
    dy = sy * r - oy * _R_KM
    dz = sz * r - oz * _R_KM
    p = math.radians(olat)
    l = math.radians(olon)
    east = -dx * math.sin(l) + dy * math.cos(l)
    north = (-dx * math.sin(p) * math.cos(l) - dy * math.sin(p) * math.sin(l)
             + dz * math.cos(p))
    up = dx * ox + dy * oy + dz * oz
    el = math.degrees(math.atan2(up, math.sqrt(east * east + north * north)))
    az = math.degrees(math.atan2(east, north)) % 360.0
    return az, el, math.sqrt(dx * dx + dy * dy + dz * dz)


class IssFeed:
    """Fetches the ISS position without blocking the main loop: call
    ``step`` every loop pass. Only the DNS lookup blocks, and it runs
    once (and again at most every minute while it keeps failing)."""

    def __init__(self):
        self.addr = None
        self.dns_tick = None
        self.sock = None
        self.poller = None
        self.stage = 0  # 0 idle, 1 connecting, 2 reading
        self.data = b""
        self.started = 0
        self.next_tick = None  # None: fetch as soon as possible
        self.lat = None
        self.lon = None
        self.ts = 0
        self.rx_tick = None  # local tick of the last new position
        self.trail = array("f")
        self.error = "loading"
        self.dirty = False

    def fresh(self, now):
        return self.rx_tick is not None and _ticks_diff(now, self.rx_tick) < _ISS_STALE_MS

    def accept(self, fix, now):
        """Store a parsed (lat, lon, ts). Returns True if it was new."""
        if fix is None:
            self.error = "bad reply"
            return False
        lat, lon, ts = fix
        if ts <= self.ts:
            return False  # the server repeated an old position
        self.lat = lat
        self.lon = lon
        self.ts = ts
        self.rx_tick = now
        self.error = None
        self.trail.append(lat)
        self.trail.append(lon)
        if len(self.trail) > 2 * _ISS_TRAIL:
            self.trail = self.trail[2:]
        self.dirty = True
        return True

    def _close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception as e:
                print("iss: close warning:", e)
        self.sock = None
        self.poller = None
        self.stage = 0
        self.data = b""

    def _fail(self, why, now):
        print("iss:", why)
        self._close()
        self.error = why
        self.dirty = True
        self.next_tick = _ticks_add(now, _ISS_BACKOFF_MS)

    def close(self):
        self._close()

    def step(self, now, wifi_ok):
        if self.stage == 0:
            if self.next_tick is not None and _ticks_diff(now, self.next_tick) < 0:
                return
            if not wifi_ok:
                if self.error != "no WiFi":
                    self.error = "no WiFi"
                    self.dirty = True
                self.next_tick = _ticks_add(now, _ISS_EVERY_MS)
                return
            if self.addr is None:
                if self.dns_tick is not None and _ticks_diff(now, self.dns_tick) < _ISS_DNS_RETRY_MS:
                    return
                self.dns_tick = now
                try:
                    self.addr = socket.getaddrinfo(_ISS_HOST, 80)[0][-1]
                except Exception as e:
                    self._fail("DNS " + repr(e)[:20], now)
                    return
            try:
                self.sock = socket.socket()
                self.sock.setblocking(False)
                try:
                    self.sock.connect(self.addr)
                except OSError as e:
                    if e.args[0] not in (115, 119):  # EINPROGRESS
                        raise
                self.poller = select.poll()
                self.poller.register(self.sock, select.POLLOUT)
            except Exception as e:
                self._fail("connect " + repr(e)[:20], now)
                return
            self.started = now
            self.stage = 1
            return

        if _ticks_diff(now, self.started) > _ISS_DEADLINE_MS:
            self._fail("timeout", now)
            # Forget the address too: the host may have moved.
            self.addr = None
            self.dns_tick = None
            return
        try:
            ev = self.poller.poll(0)
            if not ev:
                return
            flags = ev[0][1]
            if self.stage == 1:
                if flags & (select.POLLERR | select.POLLHUP):
                    raise OSError("refused")
                if flags & select.POLLOUT:
                    if self.sock.send(_ISS_REQ) != len(_ISS_REQ):
                        raise OSError("short send")
                    self.poller.modify(self.sock, select.POLLIN)
                    self.stage = 2
                return
            while True:
                try:
                    chunk = self.sock.recv(512)
                except OSError as e:
                    if e.args[0] == 11:  # EAGAIN: nothing more yet
                        if flags & (select.POLLERR | select.POLLHUP):
                            break
                        return
                    raise
                if not chunk:
                    break
                self.data += chunk
                if len(self.data) > _ISS_MAX_REPLY:
                    raise OSError("reply too long")
        except Exception as e:
            self._fail("fetch " + repr(e)[:20], now)
            return
        data = self.data
        self._close()
        self.accept(parse_iss_reply(data), now)
        self.next_tick = _ticks_add(now, _ISS_EVERY_MS)
