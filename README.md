# gps-client

A GPS and GNSS receiver monitor for Linux, written in C with [LVGL](https://lvgl.io) (v9.6). Plug in a GPS and it finds it, then shows the fix, the satellites, their signal levels, your position on a map and the raw sentences. Made to replace PyGPSClient on the uConsole with the HackerGadgets AIO board, so it's one small binary instead of a Python install, and it works with any serial or USB GPS dongle on any Linux PC. Built the same way as [adsb-radar](https://github.com/ak-rex/adsb-radar): same look, same window or fullscreen modes, same map tiles. Runs on arm64 (uConsole, DevTerm, Cardputer Zero, Raspberry Pi) and x86-64.

![gps-client in a 1024x600 window on the FIX screen with a 3D fix](screenshot.png)

## What you see

Five tabs along the top, then the fix state (3D FIX, 2D FIX, NO FIX, NO DATA, or DGPS / RTK when the receiver says so), where the data comes from and the messages per second, **REC** and **About** at the top right.

- **FIX:** latitude and longitude (decimal and degrees-minutes-seconds), altitude (metres and feet above sea level, plus the geoid separation), speed (km/h, mph, knots), course, satellites used and in view (per constellation), HDOP / PDOP / VDOP, accuracy (from GST or u-blox; otherwise an estimate from HDOP, marked as one), UTC time and date, how far the system clock is from GPS time with a **SET** button, the Maidenhead grid locator, the receiver's text messages (the antenna state, `ANTENNA OK` / `OPEN` / `SHORT`; `OPEN` or `SHORT` turns the card red with a hint to check the antenna cable while there's no fix; with a fix it's only shown, since some modules, like the Cardputer Zero Cap's, report `OPEN` with a passive antenna), and the distance travelled with a **CLEAR** button. Values turn grey when the fix is lost or stale.
- **SKY:** every satellite on a polar plot (north up, rings at 0, 30 and 60 degrees of elevation), coloured by constellation: filled when it's used in the fix, a ring when it's only in view, faded when there's no signal. Beside it, per constellation: used / in view and the average C/N0.
- **SIGNAL:** a C/N0 bar for each satellite in dB-Hz, bright when used in the fix, named `G5`, `C27` and so on (G GPS, R GLONASS, E Galileo, C BeiDou, J QZSS, I NavIC, S SBAS).
- **MAP:** your position on map tiles with the trail behind you, a heading line when moving and an accuracy circle when the receiver reports one. It follows you; drag the map to look around, then **RE-CENTRE** to follow again. **ZOOM + / -** or the mouse wheel zoom. **CLEAR TRAIL** starts the trail over.
- **CONSOLE:** the raw sentences as they come in, the rate of each type, the message, bad-checksum and byte counts, **PAUSE** and **CLEAR**.

Colours: GPS green, GLONASS orange, Galileo blue, BeiDou yellow, QZSS purple, NavIC cyan, SBAS grey.

## Finding the GPS

With no options it looks for the receiver itself, and keeps looking until one turns up:

1. **gpsd** on this computer (localhost:2947), if it's running and has a GPS. gpsd owns the port while it runs, so this is the only way to share it.
2. **Every serial port:** `/dev/serial0` and `serial1` (the Pi's UARTs), `ttyACM*`, `ttyUSB*`, `ttyAMA*` and real `ttyS*` ports, at 9600, 115200, 38400, 57600, 19200, 4800, 230400 and 460800 baud. The first port sending sentences with good NMEA or UBX checksums wins. A port that's silent at the first baud rate is skipped.

The port and baud rate that worked are saved in `~/.local/share/gps-client/settings` and tried first next time, so the second start is instant. If the GPS goes quiet for 10 s or is unplugged it starts looking again.

`--device /dev/ttyX` and `--baud N` skip the search. Opening a serial port pulses its DTR and RTS lines, which resets some boards (an ESP32 on a USB serial chip, for example), so if you have one plugged in, give `--device`.

**Receivers it reads:** anything that speaks NMEA 0183: GGA, RMC, GNS, GLL, VTG, GSA, GSV, ZDA, GST and TXT, from GPS, GLONASS, Galileo, BeiDou, QZSS, NavIC and SBAS, with the NMEA 4.1 system and signal IDs (so `GN` sentences and dual-band receivers are sorted out right). u-blox receivers also get their UBX NAV-PVT, NAV-SAT and NAV-DOP messages read when they're turned on, which gives the real accuracy and vertical speed. Proprietary sentences (`$PCAS`, `$PUBX`, ...) show in the console.

## uConsole with the HackerGadgets AIO board

The AIO board's GPS is a serial module on the Pi's UART, so it shows up as `/dev/serial0` (`ttyS0` or `ttyAMA0` depending on the compute module). Reported by AIO users, not yet checked here:

- The AIO V2's GPS is an Ai-Thinker GP-02 (GPS + BeiDou) at 9600 baud.
- The AIO V2 modules are switched off until you turn them on with HackerGadgets' `aiov2_ctl`.

On the uConsole:

- The serial console has to be off on that UART: take `console=serial0,115200` out of `/boot/firmware/cmdline.txt` (the old pygpsclient package did this for you) and reboot.
- Your user needs to be in the `dialout` group: `sudo usermod -aG dialout $USER`, then log out and back in.
- Then just run `gps-client`.

## M5Stack Cardputer Zero

On the Cardputer Zero's 320x170 screen it switches to a small layout (short tab names, two-column cards that scroll, a compact sky view, console and map) and runs from the keyboard. It's in the APPLaunch launcher as **GPS Client**.

- **GPS:** the LoRa-1262/GPS Cap's ATGM336H on `/dev/ttyS0`, found by the normal search. The Cap's 5 V supply (`/sys/class/leds/ext_5v_out`) is off until something turns it on: gps-client switches it on when it starts and back off when it quits (if it was already on, it leaves it on).
- **Permissions:** the user needs the `gpio` group for the 5 V switch (the Cardputer image's udev rule gives `gpio` write access to it), plus `dialout`, `video` and `input`.
- **Serial console off:** `console=serial0,115200` must not be in `/boot/firmware/cmdline.txt`, or the kernel console sits on the GPS port.
- **Keys:** F, X, Z and C are up, down, left and right, like in the launcher (Fn + F / Z / X / C work too), Backspace clears, and Sym + T / Sym + R are + and - for the map zoom.

## Keys

| Key | Does |
|---|---|
| 1-5, Tab, Shift+Tab | switch tabs (Left / Right too, except on the map) |
| R | start / stop recording |
| Arrows | move the map; scroll the FIX cards |
| + / -, Page Up / Page Down | zoom the map (Page Up / Down scroll the FIX cards a page) |
| Enter | re-centre the map on you |
| Space | pause the console |
| C, Backspace | clear the trail (FIX, MAP) or the console (CONSOLE); on the Cardputer Zero only Backspace, since C is an arrow there |
| A | About; any key goes back |
| Q, Esc | quit |

Fullscreen reads the keyboard straight from `/dev/input` and keeps it to itself while running, so keys don't reach the console behind it.

## Options

```
-d, --device PORT    use this serial port only, e.g. /dev/ttyS0
-b, --baud N         use this baud rate only (default: found by itself)
-g, --gpsd [HOST[:PORT]]  read from gpsd (default localhost:2947)
-i, --file FILE      replay an NMEA log, at its own pace, over and over
-x, --speed N        replay N times faster (default 1)
-m, --maps DIR       folder of map styles
-s, --style NAME     map style (default: the first one in the maps folder, else osm)
-t, --tracks DIR     where recordings go (default ~/gps-tracks)
-o, --offline        no internet: no map downloads
-w, --window         open a window
-W, --size WxH       window size (default 1024x600)
-f, --fullscreen     draw on the framebuffer
-F, --fb DEV         framebuffer device (default /dev/fb0)
-R, --rotate DEG     0, 90, 180 or 270 (default: same as the console)
-V, --version, -h, --help
```

## Screen

| Situation | What it does |
|---|---|
| A desktop is running (`DISPLAY` or `WAYLAND_DISPLAY` set) | Opens a 1024x600 window (SDL), mouse or touch through the desktop. `--size WxH` for another size. The window can be resized or maximised and the layout follows (smallest 320x170). |
| No desktop (console only) | Fullscreen on `/dev/fb0`, turned the same way as the console (`fbcon=rotate:N`), touch, mouse and keyboard from `/dev/input`. A mouse or trackball (the uConsole's) gets a small cursor that follows the screen's rotation |

`--window` and `--fullscreen` override the choice. The FIX cards fit the screen (four columns on the uConsole's 1280x720, three at 1024x600, two on small windows, where the page scrolls). Screens under 240 pixels tall or 400 wide, like the Cardputer Zero's 320x170, get the small layout.

## Maps

The same tiles as adsb-radar: `STYLE/Z/X/Y.png` in `~/.local/share/gps-client/maps`, else `/usr/share/gps-client/maps`, or wherever `--maps` points. To use the tiles you already have for adsb-radar, run with `--maps ~/.local/share/adsb-radar/maps`.

- **No maps at all:** online, it makes `maps/osm/` and downloads [OpenStreetMap](https://www.openstreetmap.org) tiles as they come on screen, keeping them for offline use. Only the tiles on screen are fetched, never whole areas.
- **Starter packs** (zoom 0-6, whole world): `atlas`, `dark-matter-brown`, `osm`, `positron` from [ak-rex.com](https://ak-rex.com): open Custom OS Images and Software, then Misc. Software. Each zip holds `maps/STYLE/`, so unzip it into `~/.local/share/gps-client/`.
- **Dark Matter and Positron** from CARTO need a free non-commercial key from https://carto.com/basemaps/apikey, on the first line of `~/.local/share/gps-client/carto-key.txt`. CARTO's terms rule out moving vehicles, so use OSM or your own tiles in the car.

When a zoom level is missing it stretches the deepest one it has. Downloads say `gps-client/0.3 (+https://github.com/ak-rex)` in the User-Agent, as OpenStreetMap asks. Map downloads tell the tile server which area you're looking at; `--offline` stops them.

## Recording

**REC** at the top right starts a recording; the button shows the time, press it again to stop. Each recording is two files in `~/gps-tracks/` (or `--tracks`), named by the GPS time it started:

- `gps-YYYYMMDD-HHMMSS.gpx`: a GPX 1.1 track, one point per fix with elevation, time, fix type, satellites and HDOP. The file is complete after every point, so a crash or pulled battery doesn't lose it.
- `gps-YYYYMMDD-HHMMSS.nmea`: every NMEA sentence as received. Play it back with `gps-client --file gps-....nmea` (add `--speed 10` to go faster).

## Setting the clock

The CLOCK card shows how far the system clock is from GPS time (about: serial sentences arrive a little after the second they describe). **SET** sets the system clock from GPS time, and the hardware clock with it, through systemd's time service. If network time is on, it goes off for a moment and back on. On a uConsole the `hackergadgets-uconsole-aio-board` package lets the logged-in user do it with no password. Anywhere else the card says so if it isn't allowed; running it as root always works, and that sets the system clock only.

## Permissions

- **Serial ports:** the `dialout` group.
- **Fullscreen:** the `video` group for `/dev/fb0` and the `input` group for touch, mouse and keyboard.
- **Cardputer Zero Cap power:** the `gpio` group.

## Building

LVGL is bundled in `lvgl/` (the same copy as adsb-radar; see `lvgl/VENDORED.txt`). It also needs the development files for SDL2 and libcurl.

```sh
git clone https://github.com/ak-rex/gps-client.git
cd gps-client
sudo apt install gcc-aarch64-linux-gnu libsdl2-dev libcurl4-openssl-dev
# to cross-compile, the same -dev packages with :arm64
make -j$(nproc)              # arm64 (aarch64-linux-gnu-gcc) -> build/aarch64-linux-gnu/gps-client
make -j$(nproc) CC=gcc       # native: x86 PC, or on the device itself
make test                    # NMEA and UBX parser tests
make clean
```

Each compiler gets its own folder under `build/`. Extra include and library paths go in `CPPFLAGS` and `LDFLAGS`. The binary needs glibc 2.38 or newer (Debian trixie, Ubuntu 24.04).

## Building the .deb

```sh
# 1. compile and put the binary in the package tree
make -j$(nproc)
install -m 755 build/aarch64-linux-gnu/gps-client gps-client/usr/bin/gps-client

# 2. copy the tree without the git placeholder, then build
rsync -a --delete --exclude=.gitkeep gps-client/ /tmp/gps-client/
dpkg-deb --root-owner-group --build /tmp/gps-client gps-client.deb
```

For amd64, build with `CC=gcc`, install `build/x86_64-linux-gnu/gps-client` and set `Architecture: amd64` in the copy's `DEBIAN/control`. The package depends on `libc6 (>= 2.38), libsdl2-2.0-0, libcurl4t64`, puts a GPS Client entry in the Accessories menu and in the Cardputer Zero's APPLaunch, and installs a man page (`man gps-client`).

## Releases

Pushing a tag like `v0.4` runs `.github/workflows/release.yml`: it builds and tests on amd64 and arm64 in Debian trixie, packages both debs and publishes them as `gps-client-amd64.deb` and `gps-client-arm64.deb` on a GitHub release, with the top changelog entry as the notes. The tag has to match the version in the Makefile and `DEBIAN/control`.

## Licence

GPL-2.0, see [LICENSE](LICENSE). LVGL is MIT.
