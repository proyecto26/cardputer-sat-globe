"""Sat Globe launcher entry. The app is /flash/sat_globe_app.mpy (with
iss_feed.mpy): the board runs out of memory compiling it from source, so
it ships precompiled. https://github.com/proyecto26/cardputer-sat-globe"""

import sys

if "/flash" not in sys.path:
    sys.path.append("/flash")

import sat_globe_app  # noqa: E402,F401  (runs the app on import)
