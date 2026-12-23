"""Checks for everything in Sat Globe that needs no device: NMEA parsing,
orbit geometry, ISS replies and the fetch state machine.

    python3 tests/test_sat_globe.py

The device modules (M5, machine, hardware) are stubbed and the final
``run()`` call is cut off, so nothing touches hardware.
"""
import math
import os
import sys
import types

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "sat_globe_app.py")
for name in ("M5", "machine", "hardware"):
    sys.modules[name] = types.ModuleType(name)
sys.modules["M5"].Lcd = object()
sys.modules["machine"].UART = object
sys.modules["hardware"].MatrixKeyboard = object

sys.path.insert(0, os.path.dirname(os.path.abspath(path)))  # iss_feed.py
src = open(path, encoding="utf-8").read()
ns = {"__name__": "sat_globe_test"}
exec(compile(src[: src.rfind("run()")], path, "exec"), ns)
import iss_feed  # noqa: E402  (the ISS half of the app)
for _k in dir(iss_feed):
    if not _k.startswith("__"):
        ns.setdefault(_k, getattr(iss_feed, _k))

Nav = ns["Nav"]
sat_direction = ns["sat_direction"]
unit = ns["unit_from_latlon"]
project = ns["project"]
view_matrix = ns["view_matrix"]


def cs(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return "${}*{:02X}".format(body, c)


# --- checksum
good = "$GPGSV,2,1,07,03,,,19,07,51,178,18,14,43,001,32,17,32,332,35,1*5E"
assert ns["checksum_ok"](good)
assert not ns["checksum_ok"](good[:-1] + "F")
assert not ns["checksum_ok"]("GPGSV,1*00")
assert not ns["checksum_ok"]("$GPGSV")
assert not ns["checksum_ok"]("")

# --- GSV with signal ID, missing el/az
n = Nav()
assert n.feed(good, 1000)
assert n.feed("$GPGSV,2,2,07,19,25,299,29,22,27,343,33,30,66,244,15,1*51", 1000)
assert n.feed("$GLGSV,1,1,02,73,,,28,83,56,316,22,1*48", 1000)
assert n.feed("$BDGSV,1,1,02,28,52,327,28,37,31,330,19,1*78", 1000)
assert len(n.sats) == 11, len(n.sats)
assert n.sats[("GP", 3)][:3] == [None, None, 19]
assert n.sats[("GP", 7)][:3] == [51, 178, 18]
assert n.sats[("BD", 28)][:3] == [52, 327, 28]
assert n.sats[("GL", 83)][:3] == [56, 316, 22]

# --- GSA with system IDs: GPS/BeiDou PRN 28 must not be confused
assert n.feed("$GNGSA,A,3,07,14,17,19,22,,,,,,,,6.1,2.6,5.5,1*3E", 1000)
assert n.feed("$GNGSA,A,3,83,,,,,,,,,,,,6.1,2.6,5.5,2*3A", 1000)
assert n.feed("$GNGSA,A,3,28,37,,,,,,,,,,,6.1,2.6,5.5,4*39", 1000)
assert n.is_used(("BD", 28)) and not n.is_used(("GP", 28))
assert n.is_used(("GL", 83)) and not n.is_used(("GL", 73))
assert n.counts() == (8, 11), n.counts()

# --- GSA without system ID falls back on PRN ranges / known sats
m = Nav()
m.feed(cs("GBGSV,1,1,01,37,31,330,19"), 0)
assert ("BD", 37) in m.sats
m.feed(cs("GNGSA,A,3,07,70,37,,,,,,,,,,6.1,2.6,5.5"), 0)
assert m.is_used(("GP", 7)) and m.is_used(("GL", 70)) and m.is_used(("BD", 37))

# --- GGA
assert n.feed(cs("GNGGA,120000.000,0430.0000,N,03015.0000,W,1,08,2.6,100.0,M,0.0,M,,"), 1000)
assert abs(n.lat - 4.5) < 1e-6 and abs(n.lon + 30.25) < 1e-6 and n.has_fix()
assert n.feed(cs("GNGGA,120001.000,,,,,0,00,,,M,,M,,"), 1100)
assert not n.has_fix() and abs(n.lat - 4.5) < 1e-6  # last position kept

# --- malformed lines never raise
for bad in ("$GPGSV,x,y*00", cs("GPGSV,2,1,07,aa,bb,cc,dd"), cs("GNGGA,1,zz,N,qq,W,1"),
            cs("GNGSA,A,3,xx"), cs("XX"), cs("GPGSV"), "$*", cs("GNGGA")):
    n.feed(bad, 1200)

# --- multi-signal merge keeps position and best SNR
k = Nav()
k.feed(cs("GPGSV,1,1,01,05,40,100,30,1"), 0)
k.feed(cs("GPGSV,1,1,01,05,,,22,8"), 10)
assert k.sats[("GP", 5)][:3] == [40, 100, 30]

# --- expiry
n.expire(1000 + 5001)
assert not n.sats and not n.used

# --- geometry
R = 6371.0
for lat, lon in ((4.5, -30.25), (-33.0, 151.0), (60.0, 10.0), (0.0, 0.0)):
    u = unit(lat, lon)
    for r in (26560.0, 42164.0):
        x, y, z, d = sat_direction(lat, lon, 123.0, 90.0, r)
        assert abs(d - r) < 1e-3
        assert abs(x - u[0]) + abs(y - u[1]) + abs(z - u[2]) < 1e-9  # zenith
        for az in (0, 90, 200, 331):
            for el in (0, 10, 45, 80):
                x, y, z, d = sat_direction(lat, lon, az, el, r)
                assert abs(d - r) < 1e-3, (d, r)
                # recompute elevation/azimuth from the result
                sx, sy, sz = x * d - u[0] * R, y * d - u[1] * R, z * d - u[2] * R
                rho = math.sqrt(sx * sx + sy * sy + sz * sz)
                el2 = math.degrees(math.asin((sx * u[0] + sy * u[1] + sz * u[2]) / rho))
                assert abs(el2 - el) < 1e-6, (el, el2)
                p, l = math.radians(lat), math.radians(lon)
                e = (-math.sin(l), math.cos(l), 0.0)
                nn = (-math.sin(p) * math.cos(l), -math.sin(p) * math.sin(l), math.cos(p))
                az2 = math.degrees(math.atan2(sx * e[0] + sy * e[1], sx * nn[0] + sy * nn[1] + sz * nn[2])) % 360
                assert abs((az2 - az + 180) % 360 - 180) < 1e-6, (az, az2)
x, y, z, d = sat_direction(0.0, 0.0, 90.0, 0.0, 26560.0)
central = math.degrees(math.acos(x))
assert abs(central - math.degrees(math.acos(R / 26560.0))) < 1e-6 and 75 < central < 77
assert y > 0 and abs(z) < 1e-9  # due east at the horizon -> further east

# --- projection: view centre maps to screen centre, east is right, north is up
mtx = view_matrix(-30.0, 4.0)
r_, u_, d_ = project(unit(4.0, -30.0), mtx)
assert abs(r_) < 1e-9 and abs(u_) < 1e-9 and abs(d_ - 1) < 1e-9
assert project(unit(4.0, -20.0), mtx)[0] > 0
assert project(unit(14.0, -30.0), mtx)[1] > 0
assert project(unit(-4.0, 106.0), mtx)[2] < 0

# --- mesh and panel
pts, lines = ns["build_mesh"]()
assert len(pts) == 3 * (12 * 13 + 5 * 19) and len(lines) == 17
rows = ns["panel_rows"](k, True)
assert len(rows) == 6 and rows[0][0] == "used 0 of 1" and rows[1][0] == "no position yet" and rows[2][0] == "GPS 1"
pn = Nav(); pn.feed(cs("GNGGA,120000.000,0430.0000,N,03015.0000,W,1,08,2.6,100.0,M,0.0,M,,"), 0)
assert ns["panel_rows"](pn, False)[1][0] == "4.50N 30.25W"
assert ns["orbit_km"]("BD", 3) == 42164.0 and ns["orbit_km"]("BD", 28) == 27906.0
buf = b"$A\r\n$B\r\npart"
class U:
    def read(self): return b"ial\n"
ls, rest = ns["read_lines"](U(), buf)
assert ls == ["$A", "$B", "partial"] and rest == b""
# --- cardinal directions at a non-trivial observer (lat 45N, lon 90E)
u = unit(45.0, 90.0)
nx, ny, nz, _ = sat_direction(45.0, 90.0, 0.0, 0.0, 26560.0)    # north
ex, ey, ez, _ = sat_direction(45.0, 90.0, 90.0, 0.0, 26560.0)   # east
sx_, sy_, sz_, _ = sat_direction(45.0, 90.0, 180.0, 0.0, 26560.0)  # south
wx, wy, wz, _ = sat_direction(45.0, 90.0, 270.0, 0.0, 26560.0)  # west
assert nz > u[2] and abs(nx) < 1e-9          # north: higher latitude, same meridian plane
assert sz_ < u[2] and abs(sx_) < 1e-9
assert ex < -0.5 and abs(ez - wz) < 1e-9     # east of lon 90E is toward -x
assert wx > 0.5
# --- SNR does not stick once the signal is lost (1 s apart reports)
q = Nav()
q.feed(cs("GPGSV,1,1,01,05,40,100,30,1"), 0)
q.feed(cs("GPGSV,1,1,01,05,40,100,,1"), 1000)
assert q.sats[("GP", 5)][2] == 0
# --- used set survives GSA -> GGA -> GSV ordering and expires by age
q.feed(cs("GNGSA,A,3,05,,,,,,,,,,,,6.1,2.6,5.5,1"), 1000)
q.feed(cs("GNGGA,120000.000,0430.0000,N,03015.0000,W,1,08,2.6,100.0,M,0.0,M,,"), 1010)
q.feed(cs("GPGSV,1,1,01,05,40,100,25,1"), 1020)
assert q.is_used(("GP", 5))
q.expire(1000 + 3001)
assert not q.is_used(("GP", 5)) and ("GP", 5) in q.sats
# --- fragmented reads and CRLF framing
class Frag:
    def __init__(self, parts): self.parts = list(parts)
    def read(self): return self.parts.pop(0) if self.parts else None
whole = (good + "\r\n").encode()
fr = Frag([whole[:10], whole[10:40], None, whole[40:]])
got = []; rest = b""
for _ in range(5):
    ls, rest = ns["read_lines"](fr, rest); got += ls
assert got == [good] and rest == b""
assert ns["orbit_km"]("GP", 40) == 42164.0 and ns["orbit_km"]("BD", 38) == 27906.0

# --- ISS: reply parsing
parse = ns["parse_iss_reply"]
ok_body = b'{"timestamp": 1796919674, "iss_position": {"latitude": "-12.3721", "longitude": "169.2774"}, "message": "success"}'
def http(body, status=b"HTTP/1.1 200 OK"):
    return status + b"\r\nContent-Type: application/json\r\n\r\n" + body
assert parse(http(ok_body)) == (-12.3721, 169.2774, 1796919674)
assert parse(http(ok_body, b"HTTP/1.1 503 Service Unavailable")) is None
assert parse(ok_body) is None                                   # no headers
assert parse(http(ok_body[:40])) is None                        # truncated
assert parse(http(b'{"message": "failure"}')) is None
assert parse(http(ok_body.replace(b"-12.3721", b"95.0"))) is None
assert parse(http(ok_body.replace(b"169.2774", b"nan"))) is None
assert parse(http(ok_body.replace(b"1796919674", b"0"))) is None
assert parse(http(b"[1, 2]")) is None
assert parse(http(b'{"message": "success", "timestamp": 5, "iss_position": null}')) is None

# --- ISS: signed elevation, azimuth and range
look = ns["look_angles"]
az, el, rng = look(4.5, -30.25, 4.5, -30.25, 420.0)
assert abs(el - 90) < 1e-6 and abs(rng - 420.0) < 1e-6
az, el, rng = look(4.5, -30.25, -4.5, 149.75, 420.0)            # antipode
assert abs(el + 90) < 1e-6 and abs(rng - (2 * 6371.0 + 420.0)) < 1e-6
az, el, rng = look(0.0, 0.0, 5.0, 0.0, 420.0)                   # due north
assert abs(az) < 1e-6 and 0 < el < 90
az, el, rng = look(0.0, 0.0, 0.0, 5.0, 420.0)                   # due east
assert abs(az - 90) < 1e-6
az, el, rng = look(0.0, 0.0, -5.0, 0.0, 420.0)                  # due south
assert abs(az - 180) < 1e-6
az, el, rng = look(0.0, 0.0, 0.0, -5.0, 420.0)                  # due west
assert abs(az - 270) < 1e-6
# horizon: central angle acos(R/(R+h)) puts it at elevation 0
c = math.degrees(math.acos(6371.0 / 6791.0))
assert abs(look(0.0, 0.0, 0.0, c, 420.0)[1]) < 1e-6
assert look(0.0, 0.0, 0.0, c + 1, 420.0)[1] < 0 < look(0.0, 0.0, 0.0, c - 1, 420.0)[1]

# --- ISS: freshness, repeated timestamps and the trail ring buffer
feed = ns["IssFeed"]()
assert feed.accept((1.0, 2.0, 100), 0) and feed.fresh(0)
assert not feed.accept((1.5, 2.5, 100), 1000)                   # same timestamp
assert not feed.accept((1.5, 2.5, 90), 1000)                    # older timestamp
assert feed.lat == 1.0 and len(feed.trail) == 2
assert not feed.fresh(60000) and feed.fresh(59999)
for i in range(50):
    feed.accept((float(i), float(i), 200 + i), 2000 + i)
assert len(feed.trail) == 2 * 36 and feed.trail[-2] == 49.0 and feed.trail[0] == 14.0
assert not feed.accept(None, 3000) and feed.error == "bad reply"

# --- ISS: panel row
row = ns["iss_row"]
blank = ns["IssFeed"]()
assert row(blank, k, 0)[0] == "ISS loading"
f2 = ns["IssFeed"](); f2.accept((-12.37, 169.28, 5), 0)
nofix = Nav()
assert row(f2, nofix, 0)[0] == "ISS 12.4S 169.3E"
assert row(f2, nofix, 60001)[0] == "ISS stale"
fx = Nav(); fx.feed(cs("GNGGA,120000.000,0430.0000,N,03015.0000,W,1,08,2.6,100.0,M,0.0,M,,"), 0)
f3 = ns["IssFeed"](); f3.accept((4.5, -30.25, 5), 0)
assert row(f3, fx, 0)[0] == "ISS UP el 90", row(f3, fx, 0)
f4 = ns["IssFeed"](); f4.accept((-12.37, 169.28, 5), 0)
assert row(f4, fx, 0)[0].endswith(" km")
assert ns["panel_rows"](fx, True, f4, 0)[0] == row(f4, fx, 0)
assert ns["panel_rows"](fx, True)[0][0].startswith("used ")
print("ALL OK")
