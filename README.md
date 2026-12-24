# Sat Globe for the M5Stack Cardputer

See the navigation satellites your Cardputer is hearing right now, drawn around the Earth or on the sky
above you, together with the International Space Station.

![Sat Globe turning the Earth, then showing the sky view](docs/globe.gif)

*Drawn by the app's own code on a simulated screen, with made-up satellites.*

- **Globe view:** where each GPS, GLONASS, Galileo and BeiDou satellite is around the Earth.
- **Sky view:** the same satellites as you would see them looking up, with north at the top.
- **ISS:** its live position and the last 6 minutes of its track. A tone plays when it rises above 10°.

## What you need

- A **Cardputer-ADV** with **UIFlow 2.0** firmware (MicroPython 1.27).
- The **Cap LoRa-1262**, for its GPS receiver. The app never uses the LoRa radio and transmits nothing with it.
- **WiFi**, only for the ISS. Set it up in the firmware or your launcher; the app uses the connection it finds.

## Install

Connect the Cardputer by USB, get this repo and, from its folder, run:

```
pip install mpremote
mpremote resume fs cp flash/iss_feed.mpy flash/sat_globe_app.mpy :/flash/
mpremote resume fs cp flash/apps/sat_globe.py :/flash/apps/
mpremote reset
```

Then open **sat_globe** from the app menu. The first GPS fix can take a few minutes, and needs a window or open sky.

If `mpremote` picks the wrong device, run `mpremote connect list` and add `connect PORT` after `mpremote`.

## Keys

| Key | What it does |
|---|---|
| `V` or space | Switch between globe and sky |
| `,` `/` | Turn the globe |
| `;` `.` | Tilt the globe |
| `C` | Centre on you |
| `I` | Centre on the ISS |
| `Q` or Esc | Leave (restarts the Cardputer) |

## Reading the screen

| On screen | Meaning |
|---|---|
| Large dot | Satellite used for your position |
| Small dot | Heard, but not used |
| Coloured ring | Listed by the receiver, no signal right now |
| Grey ring | On the far side of the Earth |
| White cross | You |
| `FIX 8/11` | 8 satellites used, out of 11 listed |
| `ISS UP el 42` | The ISS is above your horizon, 42° high |
| `ISS 5120 km` | The ISS is below your horizon, at that distance |

## How accurate is it?

- **Sky view** is what the receiver reports.
- **Globe view** is calculated: your line of sight to each satellite is extended to the usual orbit height of its
  system. Distances are not to scale, because at true scale the Earth would be too small to read.
- **The ISS** comes from [Open Notify](http://open-notify.org) every 10 seconds, assuming a height of 420 km. Good
  for knowing when to look up, not for pointing a telescope.

**Privacy:** your position stays on the device. The only request is the one to Open Notify, over plain HTTP, and it
does not include where you are.

## If something is wrong

| You see | Try |
|---|---|
| `no GPS data` | Check that the cap is firmly in place |
| `searching` for a long time | Move next to a window or outside |
| `ISS no WiFi` | Connect the Cardputer to WiFi and open the app again |
| `ISS timeout` or `ISS stale` | Open Notify is slow or down; the app keeps trying |

The app turns Bluetooth off to free memory. Leaving it restarts the Cardputer, which brings Bluetooth back.

**Tested on** a Cardputer-ADV with the launcher from
[cardputer-ai-plugin](https://github.com/proyecto26/cardputer-ai-plugin). Not tried yet: UIFlow's own app list, and the
original Cardputer.

## Change it

The code is in `src/`. The board runs out of memory compiling it, so `flash/` holds the compiled version. You need
[uv](https://docs.astral.sh/uv/):

```
python3 tests/test_sat_globe.py    # checks that need no device
uv run tools/build.py              # compile src/ into flash/
uv run tools/render.py             # redraw docs/globe.gif
```

## License

[Apache 2.0](LICENSE). Credits are in [NOTICE](NOTICE). Unofficial project, not affiliated with M5Stack.
