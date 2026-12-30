# RTKLIB on the Raspberry Pi Pico 2 W (RP2350)

An embedded port of **RTKLIB 2.4.3 b34** that turns a **raw-capable but non-RTK**
u-blox receiver (NEO/LEA-M8T class) plus a Pico 2 W into an RTK GPS for
ArduPilot. The expensive part of RTK — carrier-phase ambiguity resolution —
runs on the RP2350 instead of inside a ZED-F9P.

```
   u-blox M8T ──UBX RXM-RAWX/SFRBX──▶ ┌──────────────┐ ──NMEA──▶
                                      │   RP2350     │           ArduPilot
                                      │  RTKLIB RTK  │ ◀─RTCM3──
                                      └──────────────┘
```

## What this needs that you may not have yet

RTK is **differential**. It needs a second receiver at a surveyed point and a
data link to the drone. One base serves an entire fleet, so N drones cost
N × (M8T + Pico) + 1 base, which is what makes this cheaper than N × F9P. There
is no configuration in which a single roving receiver produces an RTK fix.

## Status

| | |
|---|---|
| RTKLIB base | 2.4.3 b34 (`rtklib_2.4.3`) |
| Host test suite | 357 checks across GPS+Galileo and GPS+GLONASS builds, all passing |
| On-target suite | 108 checks passing on the RP2350 (GPS+GLONASS build) |
| RAM (`drone-show-controller`, incl. Wi-Fi + lwIP) | **263 KB of 520 KB** (51%) |
| Flash | **547 KB of 4 MB** (13%) |
| Accuracy (simulated, 1.2 km baseline) | 1.3 mm static / 8.0 mm kinematic, horizontal RMS over fixed epochs |
| Correction link | RTCM3 from the flight controller's GPS port, checked against ArduPilot in simulation |

## Layout

```
pico/
  config/rtkpico_config.h   compile-time trimming; the one place to change sizing
  port/                     platform shims, stubs, engine, NMEA output
  sim/                      GNSS simulator + UBX encoder + scenario driver
  test/                     host tests and the shared benchmark body
  app/                      firmware, on-target bench, on-target test runner
  openocd/, scripts/        debug configuration
```

## Building

```bash
export PICO_SDK_PATH=~/pico/pico-sdk
export PATH=/opt/gcc-arm-none-eabi-10-2020-q4-major/bin:$PATH

# firmware + on-target bench/tests
cmake -S pico -B build/pico -DPICO_BOARD=pico2_w -DCMAKE_BUILD_TYPE=Release
cmake --build build/pico -j8

# host tests (no hardware needed): every test runs twice, GPS+Galileo and
# GPS+GLONASS (the M8P's pairing), as test_x and test_x_glo
cmake -S pico/test -B build/host && cmake --build build/host -j8
(cd build/host && ctest) && ./build/host/bench_host
```

Build options: `-DRTKPICO_ENABLE_GAL=ON|OFF`, `-DRTKPICO_ENABLE_GLO=ON|OFF`,
`-DRTKPICO_RTCM3=ON|OFF`, `-DRTKPICO_COPY_TO_RAM=ON|OFF`.

### Wi-Fi and caster passwords

No password is written in this repository. Set them as environment variables
before running `cmake -S`; `cmake/site_settings.cmake` lists them all.

```bash
export RTKPICO_WIFI_SSID='<network>'
export RTKPICO_WIFI_PASSWORD='<password>'
export RTKPICO_NTRIP_HOST='<caster IP>'
export RTKPICO_NTRIP_MOUNT='<mountpoint>'
export RTKPICO_NTRIP_USER='<user>'
export RTKPICO_NTRIP_PASSWORD='<password>'
```

On a Mac the passwords can stay in the Keychain. Store each once (it asks for the
password, so it stays out of the shell history):

```bash
security add-generic-password -a "$USER" -s drone-show-wifi -w
security add-generic-password -a "$USER" -s drone-show-ntrip -w
```

and put this in `~/.zshrc`:

```bash
export RTKPICO_WIFI_PASSWORD="$(security find-generic-password -s drone-show-wifi -w)"
export RTKPICO_NTRIP_PASSWORD="$(security find-generic-password -s drone-show-ntrip -w)"
```

After changing one, run the `cmake -S` command again. Without the Wi-Fi settings
the firmware that needs a network is left out of the build.

The compiled firmware contains the passwords in plain text, and so does the build
directory. Never commit or share a `.uf2`, `.elf` or `.bin` built with them.
Anyone holding a board can read them too, so give the show a Wi-Fi network of its
own. `rtk_gps` contains none.

## Flashing and debugging

The Raspberry Pi OpenOCD fork is required — upstream 0.12.0 has no RP2350
target. Build it once:

```bash
git clone --depth 1 -b sdk-2.0.0 https://github.com/raspberrypi/openocd.git ~/pico/openocd
cd ~/pico/openocd && ./bootstrap
./configure --prefix=$HOME/pico/openocd-install --enable-cmsis-dap \
            --disable-werror --disable-capstone
make -j8 && make install
```

`--disable-capstone` avoids a header-path break against Homebrew's capstone 5;
nothing here needs disassembly.

```bash
./pico/scripts/flash.sh build/pico/drone-show-controller.elf     # program over SWD
./pico/scripts/debug.sh                            # GDB server on :3333
arm-none-eabi-gdb build/pico/drone-show-controller.elf -ex 'target extended-remote :3333'
```

## Wiring

| Pin | Direction | Peer |
|---|---|---|
| GP0 | UART0 TX | rover receiver (configuration at boot) |
| GP1 | UART0 RX | rover receiver — UBX RXM-RAWX + RXM-SFRBX |
| GP4 | UART1 TX | flight controller GPS port RX — NMEA, 115200 |
| GP5 | UART1 RX | flight controller GPS port TX — RTCM3 corrections, 115200 |

The base position comes from the RTCM 1005/1006 in the corrections.

## RTK GPS firmware (`rtk_gps`)

The firmware the drone flies. It has no radio code at all: corrections reach it
only through the flight controller, and the position goes back on the same two
wires.

```
ground ─Wi-Fi, MAVLink GPS_RTCM_DATA─▶ light controller ─MAVLink─▶ flight controller
                                                           RTCM3 ▼        ▲ NMEA
                                                             RTK GPS (this board)
```

On the flight controller:

```
SERIALn_PROTOCOL 5      # GPS, on the port this board is wired to
SERIALn_BAUD     115
GPS1_TYPE        5      # NMEA
```

`GPS1_TYPE 14` (MAVLink `GPS_INPUT`) does not work for this. ArduPilot passes
corrections only to a GPS that owns a serial port, and that type has none.
ArduPilot also passes nothing on before it has heard valid NMEA, and gives a GPS
up after 4 s of silence, so the board sends empty sentences five times a second
while it has no position. Velocity and accuracy go in `$PHD` sentences, which
ArduPilot's NMEA driver reads.

Status LED (GP25; a Pico 2 W shows nothing, because its LED is on the wireless
chip, which stays off): 2 flashes a second = no corrections, 10 = corrections
arriving but not fixed, on = fixed.

### Bench: `fc_standin`

A spare Pico 2 W takes the flight controller's place. It fetches the corrections
from the caster over Wi-Fi, passes them on by ArduPilot's rules
(`port/fc_model.h`: whole messages, dropped whole when the transmit buffer is
full, nothing until the GPS has been heard), and prints the position it gets back
on USB.

| Stand-in | RTK board |
|---|---|
| GP4 | GP5 |
| GP5 | GP4 |
| GND | GND |

```bash
cmake --build build/pico -j8 --target rtk_gps fc_standin
```

### Testing

`test_fclink` runs both ends of the wire on the computer. `tools/sitl_fclink.py`
puts the board's software on the GPS port of a real ArduPilot build (SITL), sends
the corrections as `GPS_RTCM_DATA`, and checks that ArduPilot ends up with an RTK
fix in the right place.

## Wi-Fi MAVLink bridge (`wifi_bridge`)

A separate firmware for a Pico W or Pico 2 W that forwards MAVLink between a
flight controller UART and UDP port 14550. It has no RTK and no GPS injection.
It uses the light controller's flight-controller pins, so it is the first stage
of that board's firmware. At power-up it runs a light self-test on the light
controller's LED channels: red, green, blue, white, then all four, 2 s each at
5 % (`LIGHT_TEST_DUTY_PCT`), then dark. A step that stays dark is a bad LED,
driver or joint on that channel. The four channels' pulses are staggered so that
only one string is on at a time, which keeps the all-on step within a 250 mA
bench supply limit. Configure with `-DLIGHT_TEST_DUTY_PCT=50` (the maximum) for a
brighter test; then two strings can be on at once, so allow 1 A. On a bare Pico these GPIOs just toggle harmlessly; build
with `-DLIGHT_TEST=0` to leave the test out. It does not follow show colours yet.

The target is only built when the
[Wi-Fi settings](#wi-fi-and-caster-passwords) are set:

```bash
cmake -S pico -B build/pico -DPICO_BOARD=pico2_w -DCMAKE_BUILD_TYPE=Release
cmake --build build/pico -j8 --target wifi_bridge
picotool load -x build/pico/wifi_bridge.uf2 --ser <pico-serial> -f
```

Wiring to the OpenFC-Lite-Mini, using its PIO UART (`SERIAL3`, 3.3 V logic). The
pads are on the board's left edge:

| Pico 2 W | | FC pad (silkscreen) | FC GPIO |
|---|---|---|---|
| Pin 1, GP0 (UART0 TX) | -> | `RP0` | GP3, PIOUART0 RX |
| Pin 2, GP1 (UART0 RX) | <- | `TP0` | GP2, PIOUART0 TX |
| Pin 3, GND | -- | `GND` | |
| Pin 39, VSYS | <- | `5v` | |

Power the Pico from the FC's 5 V pad or from its own USB, never both: the Pico's
VBUS diode would let USB feed the FC's 5 V rail. The `RP0` pad is also pin 4 of
the ESC connector, so an ESC that drives its telemetry wire will fight the Pico.
Leave that wire unconnected.

On the flight controller, then reboot it:

```
SERIAL3_PROTOCOL 2
SERIAL3_BAUD 460
```

That is 460800 baud, about 46 KB/s. Change the rate with `FC_BAUD` in
`app/wifi_bridge.c`, and keep the two matched. 460800 keeps the FC's PIO UART
receive interrupt at one per 22 us; going higher costs FC CPU time for little gain.

QGroundControl needs no setup if the computer is on the same network: it listens
on UDP 14550 and connects when it hears the bridge. The bridge broadcasts until
a ground station answers, then sends only to that station. After 10 s of silence
from the station it goes back to broadcasting. If broadcasts don't get through,
add a UDP comm link in QGroundControl with the Pico's address as a target.

The onboard LED blinks slowly while Wi-Fi is down, stays on when connected and
flickers with traffic. USB serial prints a status line every 3 s with the IP
address, signal strength, ground station, FC system id and byte counts each way.

## Light bridge (`light_bridge`): the light controller's flight firmware

`light_bridge` is what flies on the light controller. It does everything
`wifi_bridge` does, and adds the following:
- It drives the four LED channels from show commands.
- It owns the drone's MAVLink system id.
- It reports board temperature and LED power.
- It serves a web page for testing and calibration.

It uses the same build (Wi-Fi network given at configure time), the same
wiring and the same FC parameters (`SERIALn_PROTOCOL 2`, `SERIALn_BAUD 460`):

```bash
cmake --build build/pico -j8 --target light_bridge light_bridge_ota light_pt
./pico/scripts/flash_light.sh build/pico          # first time, over SWD (see below)
python3 pico/tools/ota_update.py build/pico/light_bridge_ota.bin --all   # afterwards
```

### Routing

| From | What | Goes to |
|---|---|---|
| Ground | `LED_CONTROL` (#186) for this drone or for all (`target_system` 0) | consumed: drives the LEDs |
| Ground | anything with a `target_system` that is another drone's | dropped, so 40 drones' traffic doesn't flood each UART |
| Ground | everything else, including `GPS_RTCM_DATA` (fragmented RTCM too) and heartbeats | the FC, unchanged |
| FC | `DEBUG_VECT` named `rgb` (Skybrush show firmware, `SHOW_LED0_TYPE 1`) | consumed: drives the LEDs |
| FC | everything else | the ground station, by unicast |

Frames are never rewritten. Field offsets come from `port/mav_msginfo.c`, which
`tools/gen_mavmsg.py` generates from pymavlink's ardupilotmega dialect.

Until a ground station has sent something, only heartbeats are broadcast to
UDP 14550, so QGroundControl can find the drone without 40 drones broadcasting
their whole telemetry. The first unicast packet from the ground makes the
bridge reply to that address. After 10 s of silence from it, the bridge goes
back to broadcasting heartbeats.

### Light commands

`LED_CONTROL` uses `pattern` and `custom_bytes` like this:

| `pattern` | `custom_len` | `custom_bytes` | Result |
|---|---|---|---|
| 0 | any | ignored | off |
| 255 | 3 | R, G, B | colour; white is synthesised from the grey part using the calibrated W mix |
| 255 | 4 | R, G, B, W | colour with explicit white |
| 255 | 5 | R, G, B, W, fade | as above, fading over `fade` x 10 ms |
| 250 | 3 | on, brightness, period s | colour cycle (see below) |
| 251 | 1 | on | direction mode (see below) |
| others | | | ignored |

All values are 0-255. Example with pymavlink, setting drone 12 to dim red:

```python
mav.led_control_send(12, 0, 0, 255, 4, [40, 0, 0, 0] + [0] * 20)
```

Each colour goes through gamma 2.2, then the per-channel calibration gain, then
the limits below. The result is a 500 Hz, 16-bit PWM on each AL8860 (the
datasheet recommends dimming at or below 500 Hz). The four channels' pulses are
spread across the period, so up to 25 % duty no two strings draw at once.

What happens when commands stop:
- **Skybrush `rgb` stream:** the LEDs fade to dark 2 s after the stream stops, so
  a drone that loses its show link doesn't freeze on a stale colour.
- **`LED_CONTROL` and the web page:** these are set-and-hold, and the colour stays.
- **A colour set from the web page:** it takes priority over the show stream for
  30 s.

### Limits

| Limit | Default | Notes |
|---|---|---|
| Average LED power | 5 W over 30 s | Short flashes above it are allowed. Once the 30 s average reaches the budget, output is scaled to hold it there. Settable on the web page (calibration, "Budget") |
| Temperature (NTC `TH1`, GPIO26) | full output to 60 C, linear to off at 80 C | |
| NTC fault (open or shorted) | output halved | |

The power estimate uses red 4.4 W and green, blue and white about 6.5 W per
string at 100 %. Both the budget and the temperature points are the
README's estimates. Run the enclosed-board bench test before trusting them.

### System id

Every drone needs its own MAVLink system id (1-250). The light controller keeps
it in the last flash sector and sets it on the flight controller, so the FCs
need no per-drone setup:

1. **First boot:** the id is a placeholder derived from the Wi-Fi MAC, and the
   board calls itself `light-xxxxxx` (last three MAC bytes). With 40 drones,
   placeholders will collide, so the bridge leaves the FC alone until an id is
   assigned.
2. **Assign:** open the board's page (`http://light-xxxxxx.local/`, or its IP) and
   enter the drone number under "Drone ID". It is saved, the board becomes
   `lightNN`, and it starts syncing.
3. **Sync:** when the FC's heartbeat shows a different id, the bridge sends
   `PARAM_SET MAV_SYSID` (falling back to `SYSID_THISMAV` on older ArduPilot),
   waits for the FC to confirm the value, and sends
   `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`. It never does this while the FC reports
   armed, and gives up after three tries; the web page shows the sync state.

Light controllers announce themselves to each other on UDP 14560 every 2 s. If
two live ones use the same id, both web pages show a warning naming the other,
and both status LEDs double-blink. Every board's page also lists every other
board it hears, with links, so you can reach all 40 from any one of them.

The bridge itself is component 25 (`MAV_COMP_ID_USER1`) under the same system
id. It sends a heartbeat (type `ONBOARD_CONTROLLER`, autopilot `INVALID`) to the
ground station.

### Telemetry

Once a second, to the ground station and to the FC:

| `NAMED_VALUE_FLOAT` | Meaning |
|---|---|
| `LEDTEMP` | board temperature, C (NaN if the NTC is faulty) |
| `LEDPWR` | estimated LED power, W |
| `LEDDRT` | temperature derating, 1 = none, 0 = LEDs off |

A `STATUSTEXT` warning is sent when derating starts (at most every 30 s), and a
critical one when the LEDs are cut at 80 C. A notice follows once the board has
been back under 60 C for 10 s.

ArduPilot logs both kinds of message it receives on a MAVLink port:
- `NAMED_VALUE_FLOAT` goes to the `NVAL` log message (with the source system and
  component).
- `STATUSTEXT` goes to `MSG`.

So the values end up in the FC's dataflash log. In QGroundControl, open
Analyze Tools > MAVLink Inspector, pick the vehicle and component 25, and
expand `NAMED_VALUE_FLOAT`. Tick a field to plot it. The warnings appear in
QGroundControl's message list.

### Web page

`http://<board>/` (or `http://lightNN.local/` on systems with mDNS) shows:
- status: id, FC and ground station links, temperature, power, battery,
  Wi-Fi and firmware
- colour sliders (R, G, B, W and a W mix)
- calibration: per-channel gains, white mix and power budget, saved to flash
- the drone id field
- the other boards on the network

The JSON API it uses:

| Request | Parameters (url-encoded) |
|---|---|
| `GET /api/state` | |
| `POST /api/led` | `r`, `g`, `b`, optional `w`, optional `fade` (ms) |
| `POST /api/cal` | `r`, `g`, `b`, `w`, `mix` (percent), `budget` (W), `save=1` to store |
| `POST /api/sysid` | `id` (1-250): store and apply |
| `POST /api/test` | runs the short self-test |

Saving is refused while the FC reports armed. There is no authentication:
anyone on the show network can change colours, calibration and ids. Keep the
show network closed (WPA2, no guest access).

At power-up, and from the web page's button or `POST /api/test`, a self-test
shows red, green, blue and white for 0.25 s each at 5 % duty
(`LIGHT_BOOT_TEST=0` skips it at power-up). The LED pins are driven low from a
constructor before `main()`. The PWM takes over only after both slices have
wrapped once: compare levels are double-buffered, and an inverted output still
holds pwm_init()'s level 0 ("on") until the first wrap, which used to flash
white at full current for about 1 ms at every boot.

### Colour cycle and direction mode

Two automatic modes sit on top of whatever colour the show, `LED_CONTROL` or
the web page last set. Highest priority first:

| Mode | Turned on by | Shows |
|---|---|---|
| Direction | the RC switch, the web page, or `LED_CONTROL` pattern 251 | red flying away from home, blue flying back, brighter further out |
| Colour cycle | the web page, or `LED_CONTROL` pattern 250 | a smooth sweep through every hue, at a set brightness and period |
| Base colour | show stream, `LED_CONTROL` 0/255, web sliders | as before |

When a mode ends, the base colour comes back. Picking a colour on the web page
stops the colour cycle. The gamma, calibration, power budget and temperature
derating apply to everything. The active mode is shown on the web page and
sent once a second as `NAMED_VALUE_INT` `LEDMODE`:

| Value | Mode |
|---|---|
| 0 | off |
| 1 | show |
| 2 | `LED_CONTROL` |
| 3 | web |
| 4 | self-test |
| 5 | colour cycle |
| 6 | direction |

**Direction mode.**
- **Colour:** the radial speed is the horizontal velocity projected on the
  direction from home, `(vN dN + vE dE) / |d|`. Above +0.5 m/s it shows red,
  below -0.5 m/s blue. In between it keeps the last colour, so hovering or
  circling doesn't flicker; before the first decision it is dim white.
- **Brightness:** it rises from "At home" (default 10 %) to full at "Full at"
  (default 100 m).
- **No data:** with no GPS position or no home, it shows a slow dim purple
  pulse.
- **Inputs:** `GLOBAL_POSITION_INT` and `HOME_POSITION` from the FC. While the
  mode is enabled, the bridge checks every 2 s that position (and the switch
  channel) arrive at least 4 times a second. If not, it sends
  `MAV_CMD_SET_MESSAGE_INTERVAL` for 5 Hz. That setting is per link on
  ArduPilot, and this link is also the ground station's, so the bridge only
  ever raises a rate, never lowers one. It asks for `HOME_POSITION` with
  `MAV_CMD_REQUEST_MESSAGE` until home is known, then every 30 s. ArduPilot
  also sends it when home moves.

**The switch.** No FC-side binding is needed. ArduPilot reports every RC
channel in `RC_CHANNELS`, and the bridge reads the switch channel from that
on the UART. Setup:
1. In EdgeTX, Model > Mixes, put a two-position switch on a free channel, for
   example channel 10 (high = on). ELRS sends channels 5-12 in Hybrid mode,
   and up to 16 with a 16-channel packet rate.
2. On the FC, set that channel's `RCn_OPTION 0` (e.g. `RC10_OPTION 0`) so
   ArduPilot doesn't act on it.
3. On the light controller's page, under Direction mode, set "Switch ch" to 10
   and "On above" to 1700 µs, then Save. The page shows the switch position
   live.

If `RC_CHANNELS` stops (link lost), the mode keeps the switch's last position.

**On the bench**, the Preview buttons (`POST /api/dirsim`, with `n`, `e`, `vn`,
`ve` in metres and m/s, `nohome=1` or `off=1`) feed a made-up position for
15 s, so you can see the colours without flying.

**API.**

| Request | Parameters |
|---|---|
| `POST /api/demo` | `on` (0/1), `bright` (1-255), `period` (s) |
| `POST /api/direction` | `web` (0/1 to force it on or off), `rc` (channel, 0 = none), `thresh` (µs), `max` (m), `min` (%), `save=1` |

**`LED_CONTROL`.**

| `pattern` | `custom_bytes` | Effect |
|---|---|---|
| 250 | on, brightness, period s | colour cycle (`[1, 80, 10]`, or `[0]` to stop) |
| 251 | on | direction mode (`[1]` on, `[0]` off). The RC switch still turns it on independently |

### Wi-Fi networks

The network name and password given at build time
([Wi-Fi and caster passwords](#wi-fi-and-caster-passwords)) are only the factory default. Each board keeps
up to three more networks in its settings sector. Firmware updates don't
touch them. It tries them in order, then the built-in one. Each try gets 20 s;
after a full round it waits 5 s and starts again. A dropped connection is
retried on the same network first.

**Changing networks (web page "Wi-Fi" card, `POST /api/wifi`, or `tools/set_wifi.py`):**
- **Test & switch** (`action=test`): the board tries the network for up to
  30 s. If it joins, the network is stored first and the board stays on it
  (reach it there as `lightNN.local`). If it doesn't (wrong password, not
  found, timeout), the board goes back to the network it was on and the page
  says why. A typo can't strand a board.
- **Save for later** (`action=add`): stores a network without switching. The
  board falls back to it whenever its current network is gone. Use this to
  prepare the fleet for a venue before its access point is up, then just turn
  off the old one.
- **Forget** (`action=remove`): drops a stored network. The built-in one always
  stays.

Passwords are never sent back by the API or shown on the page. They do travel
unencrypted over the network, as everything on the page does.

```bash
python3 pico/tools/set_wifi.py list --all
python3 pico/tools/set_wifi.py add  --all venue-ap 'venue password'
python3 pico/tools/set_wifi.py switch --host light12.local new-ap 'new password'
```

**Setup hotspot (recovery):** if no known network has been joined for 2
minutes, the board starts its own access point, `<hostname>-setup` (for
example `light12-setup`), password `lightsetup`. Join it from a phone or
laptop and open `http://192.168.4.1/` to fix the networks. The same page and
API are there.
- Every 3 minutes the board leaves the hotspot to try the stations again, but
  not while someone has used the page in the last 2 minutes.
- It never starts while the FC is armed (or was in the last minute).
- "Start setup hotspot" on the page (`action=hotspot`) starts it at once.
- The status LED shows a long on with a short off while the hotspot is up.

**Updates and networks:** a Wi-Fi update records which network it arrived on,
and the trial firmware tries that one first. The trial must join it, or the
setup hotspot if that is how the update came, within the boot ROM's 16.7 s
trial window. That keeps the rollback check meaningful: the network was there
seconds earlier, so failing to get back on it points at the new firmware.
Network changes no longer need a firmware update at all.

### Firmware updates over Wi-Fi

The flash is split by the RP2350 boot ROM's partition table
(`config/light_pt.json`). Updates go into the slot the board is not running
from, and the boot ROM only keeps them once they have proved they work.

| Offset | Size | Contents |
|---|---|---|
| 0x000000 | 4 KB | partition table |
| 0x002000 | 960 KB | slot A |
| 0x0F2000 | 960 KB | slot B |
| 0x1FF000 | 4 KB | settings: drone id, calibration (never touched by updates) |

The build produces two images of the same firmware:

| Image | Use |
|---|---|
| `light_bridge.bin` | installed in slot A over SWD, once per board |
| `light_bridge_ota.bin` | flagged try-before-you-buy (TBYB), for Wi-Fi updates |

The version is the build time: minutes since 2026-01-01, set when CMake
configures. So re-run `cmake -S pico -B build/pico` before building an
update. The firmware refuses an image with the same version, and refuses an
older one unless asked (`?downgrade=1`, `--downgrade`, or the web page's
checkbox).

**One-time setup per board (SWD).** Wire the debug probe as for the first
flash, then:

```bash
./pico/scripts/flash_light.sh build/pico [probe-serial]
```

This writes the partition table, puts `light_bridge.bin` in slot A and
invalidates slot B. The settings sector is not touched, so the drone id and
calibration survive. Older settings are migrated automatically. Don't
`program` an `.elf` with OpenOCD on a partitioned board: it links at
0x10000000 and would overwrite the partition table.

**An update:**
1. `POST /api/ota` with the image as the body and its SHA-256 in an
   `X-Image-SHA256` header. The web page's Firmware card and
   `tools/ota_update.py` both do this.
2. The upload is refused while the FC is armed, or if it was seen armed in the
   last minute.
3. While it is written, the status LED flickers fast. MAVLink keeps flowing,
   with short gaps during the ~45 ms sector erases.
4. The target slot's first sector is erased at the start and written last. An
   interrupted or corrupted upload therefore leaves nothing bootable there, and
   the board carries on as it was.
5. The hash is checked over the received data, then again over what was
   written to flash.
6. The board then reboots with a flash-update boot into the new slot. The boot
   ROM runs the TBYB image as a trial, with its watchdog armed (about 16.7 s).
7. The new firmware accepts itself (`rom_explicit_buy`) once Wi-Fi is up and it
   has run for 5 s. If it crashes, hangs or never joins Wi-Fi, the watchdog
   reboots the board, and a normal boot never picks an unaccepted TBYB image,
   so it is back on the old slot.
8. The web page and `/api/state` (`ota`) show the running slot, version, any
   trial in progress and the result of the last update. A `STATUSTEXT` reports
   "firmware updated" or "update rolled back" to the FC log and the ground
   station. `ota` also carries diagnostics: `uptime_ms`, `boot_type` (4 =
   flash-update boot), `tbyb_flags`, and `buy_rc` / `buy_tries` from the accept
   call.

**The fleet:**

```bash
python3 pico/tools/ota_update.py build/pico/light_bridge_ota.bin --all
python3 pico/tools/ota_update.py build/pico/light_bridge_ota.bin light12.local 192.168.50.211
```

`--all` finds boards from their UDP 14560 announcements. Four boards update at
a time (`--parallel`), and armed drones are skipped. The script waits for each
board to come back and prints whether it ended up updated or rolled back.

**Recovery:** the SWD install above always works. It rewrites the partition
table and slot A whatever state the flash is in, and keeps the settings.

**Rollback test:** configure with `-DLIGHT_OTA_TEST=ON` to also build
`light_bridge_ota_nobuy.bin`. It never accepts itself, so installing it must
end with the board back on its previous version after about 17 s.

### Networks with 40 or more drones

- **Access point:** most consumer access points struggle past 30-50 clients.
  Use one rated for the count (most enterprise and prosumer ones are), or split
  the fleet across two APs on different, non-overlapping channels. The bridges
  find the ground station by its first packet, so they need no per-AP setup.
- **Stream rates:** keep them modest. Ground stations ask for their own rates;
  for a show server, a few Hz of position and status per drone is plenty.
  Every drone's traffic shares one channel.
- **Unicast:** keep the ground station's traffic unicast. Broadcast on 2.4 GHz
  goes out at the slowest basic rate, which is why the bridge only broadcasts
  heartbeats.

## Base corrections over Wi-Fi (NTRIP)

Corrections come from `str2str` on a Raspberry Pi attached to the base
receiver. The address, mountpoint and login come from the environment: see
[Wi-Fi and caster passwords](#wi-fi-and-caster-passwords). The mountpoint must
match `str2str`'s.

The client is deliberately tolerant of what answers on the far end, so the
same firmware works against either of the usual `str2str` output modes:

```bash
# NTRIP caster (RTKLIB 2.4.3+) — mountpoint must match NTRIP_MOUNT
str2str -in serial://ttyACM0:115200 -out ntripc://:2101/RTCM3

# plain TCP server — mountpoint is ignored, RTCM starts immediately
str2str -in serial://ttyACM0:115200 -out tcpsvr://:2101
```

It handles `ICY 200 OK` (NTRIP v1), `HTTP/1.1 200 OK` (v2), and a bare RTCM3
stream. If the caster rejects the mountpoint it replies with a source table,
and the status line prints the mountpoint names the caster *does* offer —
that is nearly always the misconfiguration.

lwIP runs from an alarm IRQ (`pico_cyw43_arch_lwip_threadsafe_background`),
not polled. This matters: the main loop sits inside `rtkpos()` for ~100 ms per
epoch, and the polling variant would stall TCP for exactly that long, every
epoch. Corrections land in an 8 KB ring buffer from the lwIP callback.

Wi-Fi loss, caster restart and RTCM silence each trigger a reconnect with
exponential backoff (2 s to 30 s). Losing corrections is never fatal — the
engine keeps producing a single-point position, which is a better thing to
hand a flight controller than nothing.

The health line on USB reports the whole chain:

```
stat=1 ns=12 age=0.8 ratio=6.4 | sol=241 fix=238 flt=3 | rtkpos 104/119 us | ...
  ntrip: state=5 wifi=1 ip=192.168.4.168 rssi=-26 rtcm=18242 B rc=0 ... | caster accepted /RTCM3
```

### Testing without a base station

`scripts/test_caster.py` is a minimal NTRIP caster that serves valid RTCM3
1005 frames, so the network path can be exercised on the bench:

```bash
./pico/scripts/test_caster.py --port 2101 --mount RTCM3
```

It carries a station position but no observations, so the firmware will show
corrections arriving and a base position adopted while still reporting a
single-point solution.

### If corrections never arrive

The firmware prints its own DHCP address for exactly this reason. If it is on
the caster's subnet but nothing connects, suspect **client isolation** on the
access point (also called AP isolation or guest mode): clients can reach the
gateway but not each other, so ARP resolves while TCP never completes. The
drones and the Pi must be on a network that permits client-to-client traffic.

On the ArduPilot side: `SERIALn_PROTOCOL=5` (GPS), `SERIALn_BAUD=57`,
`GPS_TYPE=5` (NMEA). GGA carries the RTK status (4 = fixed, 5 = float) and GST
carries the per-axis standard deviations the EKF uses for weighting.

## How the port was made to fit

Stock RTKLIB needs ~550 KB of RAM for a rover+base session — more than the
RP2350 has. Almost all of it is features this port never uses:

| Removed from `nav_t` | Saved |
|---|---|
| SBAS ionospheric grid (`sbsion[11]`) | 71 KB |
| SSR / PPP-RTK corrections | 37 KB |
| Satellite antenna PCV tables | 29 KB |
| QZSS LEX ephemerides | 19 KB |
| SBAS satellite corrections | 12 KB |
| RTCM2 DGPS corrections | 4 KB |

`nav_t` collapses from roughly 200 KB to a few KB. Dropping the unused SBAS
satellite slots (an empty PRN range) also removes 39 entries from `MAXSAT`
under 2.4.3, which shrinks the EKF covariance substantially. Run
`build/host/memreport` and `memreport_stock` to see the current numbers both
ways; a stock rover+base session does not fit in 520 KB, and the trimmed one
uses about half.

2.4.3 makes the trimming matter *more*, not less: `MAXOBS` rose to 96, the
SBAS range to PRN 158, Galileo to PRN 36, and IRNSS was added — so untrimmed
`MAXSAT` is larger than in 2.4.2.

Every change to `src/` is behind `#ifdef RTKLIB_EMBEDDED` (or a
feature-specific `RTKLIB_NO_*`) and is inert in a normal build — all 33
upstream sources still compile unchanged with every constellation enabled.

### Note on XIP

RP2350 already executes from flash through the XIP cache, so the ~251 KB of
code was never the constraint; the 520 KB limit applies to *data*, which XIP
cannot relocate. Pico 2 W does not populate the external QSPI PSRAM that
RP2350 can otherwise address. `-DRTKPICO_COPY_TO_RAM=ON` does the opposite —
spends SRAM to remove XIP cache misses from the filter — and is available as a
performance option now that there is RAM to spare.

### NFREQ must be 2, not 1

2.4.2's `prange()` opened with `if (NFREQ<2 || ...) return 0.0`, so an
`NFREQ==1` build rejected every satellite and could never get a single-point
fix. 2.4.3 removed that guard, but `prange()` still reads `obs->P[1]` and
`obs->code[1]` unconditionally before the `ionoopt` test, which at `NFREQ=1`
indexes one past `double P[NFREQ+NEXOBS]`. So `NFREQ=1` remains undefined
behaviour, just a quieter kind.

The count that drives processing and the EKF state size is `prcopt_t.nf`,
which the engine pins to 1. `NFREQ=2` sizes the arrays; `nf=1` keeps the
filter single-frequency — the standard RTKLIB configuration for an L1-only
receiver.

## Testing

The simulator generates a Walker constellation, computes true observables for
a base and a rover, encodes them as **byte-exact UBX**, and feeds them to the
engine one byte at a time. Ephemerides go out as real GPS LNAV subframes
through `RXM-SFRBX`, so `save_subfrm()` → `decode_frame()` → `decode_ephem()`
are all exercised — nothing is injected behind the decoder's back.

GLONASS is simulated the same way, and it is the GPS+GLONASS build (`_glo`)
that matches the firmware. The 24 satellites fly the real 3-plane layout with
the real slot→channel table. Each observes on its own FDMA carrier
(1602 MHz + 0.5625 MHz × channel, ionosphere scaled to match) and reports its
channel in RAWX `freqId`. The ephemerides are PZ-90 state vectors, integrated
by RTKLIB's own `geph2pos()` and broadcast as real navigation strings 1–4
(Hamming code included) through `RXM-SFRBX`. They sit on the broadcast
resolution grid, so what the rover decodes is bit-identical to the orbit the
observations came from. A station can also carry per-channel GLONASS code
biases (`sim_station_t.glo_code_bias`), and the base can speak RTCM3 — 1005
plus MSM7 1077/1087 from RTKLIB's own encoder — instead of UBX
(`SIM_BASE_RTCM3`).

`test_ubx` (53 checks; 76 in the GLONASS build) covers RAWX round-tripping,
LNAV bit packing (decoded ephemeris agrees with truth to 4 mm of satellite
position), GLONASS string encode → decode (bit-exact state vector, adjacent
slots, channel recovery), cycle-slip flagging, and framing robustness against
junk, bad checksums and truncation.

`test_rtk` (24 checks; 36 in the GLONASS build) covers static and kinematic
convergence, recurring cycle slips, half-cycle flags, base-link dropout and
recovery, and accuracy against baseline length. The GLONASS build adds
GPS+GLONASS fixing, an RTCM3 MSM7 base, and the 2026-09-21 field fault:
per-channel GLONASS code biases plus a receiver-wide lock loss every 25 s.
That last one fixes on wrong integers (~1.5 m off) with RTKLIB's stock GLONASS
code weight and must never produce a wrong fix with `EFACT_GLO_CODE`.

Two bugs the tests caught, both worth knowing about:

- **Receiver clock bias in the transmit time.** RTKLIB derives transmit time
  as `t_obs − P/c − dts`, which because `P` contains `c·dtr` equals
  `t − r/c − dtr`. The simulator originally ignored `dtr`. Since rover and base
  clocks differ by ~10⁻⁴ s, each station's satellite position was displaced by
  up to 0.4 m of orbital motion — a per-satellite bias of ~1 cycle that does
  *not* cancel in the double difference. Ambiguity resolution never fixed.
  With it corrected, all single-differenced ambiguity errors collapse to a
  single constant (the unobservable common offset), exactly as theory says.
- **Cold-start filter poisoning.** Observations arrive before ephemerides do.
  With `dynamics=1`, `rtkpos()` coasts the state forward even when `pntpos()`
  fails, so those pre-ephemeris epochs drove the filter to 20 km errors it
  never recovered from. The engine now gates `rtkpos()` on having ephemerides
  for at least 4 satellites, which also stops a garbage position reaching the
  flight controller.

Both were in the *test rig*, not RTKLIB — but each would have appeared
identically as "RTK never fixes" on real hardware.

### On the target

`test_target` runs `test_ubx` and `test_rtk` on the RP2350 itself and prints
its own heap high-water mark and deepest stack use at the end (last run:
414 of 446 KB heap, 12,988 of 24,576 bytes stack). Two things make it fit:

- **One engine, on the heap.** The RTK tests borrow a single `rtkeng_t` and
  `sim_scenario_t` that the runner allocates once (`test_rtk_suite()`); the
  host `main()` does the same. Statically there were two of each, 340 KB of
  bss, which left the engine too little heap to start.
- **A real stack.** RTKLIB needs ~13 KB of stack; the SDK gives core 0 the two
  4 KB scratch banks with the heap free to grow up to them. `rtkpico_stack_guard()`
  (`pico/CMakeLists.txt`) reserves `RTKPICO_STACK_RESERVE` (16 KB) below the
  banks by overriding one SDK linker include, `pico/linker/section_end.incl`,
  so that `__StackLimit` -- where the SDK's own `_sbrk` stops the heap -- sits
  lower. It also enables `PICO_USE_STACK_GUARDS`, which on the RP2350 arms the
  stack-limit register `MSPLIM` at the new bottom, so an overflow faults
  instead of corrupting the heap. No SDK function is replaced. Re-check
  `section_end.incl` against the SDK's copy when upgrading the SDK.

The firmware apps do not use `rtkpico_stack_guard()` yet, though they run the
same `rtkpos()` path and so need the same stack.

### Replaying a field capture

The simulator cannot reproduce what a real sky and real receivers do, so field
problems are diagnosed from recordings instead. Build `rtk_bench` with the raw
dump enabled, record it, and replay the bytes on the host:

```bash
# firmware: every rover and correction byte also goes out as X,U / X,R lines.
# CMAKE_C_FLAGS replaces the SDK's CPU flags rather than adding to them, which
# is why they are spelled out.
cmake -S pico -B build/dump -DPICO_BOARD=pico2_w -DCMAKE_BUILD_TYPE=Release \
      -DRTKPICO_ENABLE_GLO=ON -DRTKPICO_ENABLE_GAL=OFF \
      -DCMAKE_C_FLAGS="-mcpu=cortex-m33 -mthumb -march=armv8-m.main+fp+dsp -mcmse -mfloat-abi=softfp -DRTK_BENCH_RAWDUMP=1"
cmake --build build/dump --target rtk_bench && ./pico/scripts/flash.sh build/dump/rtk_bench.elf

# record with the rover static and undisturbed
./pico/scripts/capture.py -o field.log --minutes 15

# replay is built against the GPS+GLONASS library, the pairing the firmware
# flies; a capture only reproduces with the same constellations compiled in
cmake -S pico/test -B build/host && cmake --build build/host --target replay
./build/host/replay field.log
```

The replay is bit-identical to what the board computed, so every engine
experiment runs at the desk: `--gps`, `--static`, `--thres`, `--minlock`,
`--elmin` and so on. The receiver's own `NAV-RELPOSNED` rides in the same UBX
stream and is the reference. With the rover static at a known baseline (take
the receiver's fixed result), two options answer most questions:

- `--ref E N U` scores every one of our solutions against it, so a *wrong*
  fix is counted as wrong rather than as a fix.
- `--dd E N U` prints per-satellite double-difference residuals of the raw
  observations. Code DDs should average zero; phase DDs should stay flat
  within an unbroken arc. A satellite that fails either feeds the filter a
  bias that no tuning will remove. `--ddtrace G26` prints one satellite's series.

Every replay also reports **receiver-wide carrier-lock losses**: epochs where
nearly every satellite's lock time resets at once while C/N0 holds steady.
That is the receiver, not the sky, and each one resets every ambiguity in our
engine and in the receiver's own RTK. `rtk_bench` shows the same count live on
its `lock:` line (rule in `port/lockloss.h`). To find the trigger, build it
with `-DRTK_BENCH_WIFI=0` (radio never powered, so no corrections either) or
`-DRTK_BENCH_TEE=0` (corrections still flow to our engine but are no longer
written to the receiver's UART), and compare rates with the antenna in the
same spot.

`--split PREFIX` writes the raw `.ubx` and `.rtcm3` streams for stock RTKLIB
(`convbin`, then `rnx2rtkp`), which settles whether a problem is ours or
RTKLIB's. Stock 2.4.3 b34 `rnx2rtkp -sys` is broken -- its switch has no
`break`s, so any letter enables every system -- so select systems with a config
file line such as `pos1-navsys=1` instead.

## Performance

Measured on the RP2350 at the stock 150 MHz, DWT cycle counter, `rtkpos()`
only (decode and NMEA are negligible by comparison):

| Configuration | nx | sats | mean | worst |
|---|---:|---:|---:|---:|
| GPS+GAL, AR fix+hold | 65 | 12 | 107 ms | 119 ms |
| GPS+GAL, AR off | 65 | 12 | 71 ms | 89 ms |
| GPS only, AR fix+hold | 35 | 7 | 43 ms | 51 ms |
| GPS only, AR off | 35 | 7 | 35 ms | 44 ms |
| GPS only, AR + `dynamics=1` | 41 | 7 | 110 ms | 117 ms |

**The state dimension is the lever, not the satellite count.**
`nx = NP + MAXSAT`, and `resamb_LAMBDA()` and `udpos()` form matrix products
over the *full* state dimension rather than over the satellites in view. Going
from GPS+GAL to GPS-only takes `MAXSAT` from 62 to 32 and cuts the epoch cost
by 2.5×, even though the visible-satellite count only drops from 12 to 7.

**`dynamics=1` is expensive.** It adds six states but, more importantly, a
full `F·P·Fᵀ` propagation — two `nx³` products per epoch. At `nx=41` that
costs more than everything else combined (110 ms vs 43 ms at `nx=35`). It is
off by default purely for that reason: it works correctly, but at 5 Hz with
GPS+Galileo it would not fit the epoch budget.

Leaving it off costs nothing, because the velocity ArduPilot receives does not
come from those states — `pntpos()` runs `estvel()` on the Doppler every epoch
and `relpos()` only overwrites `sol.rr[0..2]`, so `sol.rr[3..5]` carries a
Doppler velocity regardless of `dynamics`.

### Choosing a solution rate

At 150 MHz, GPS+GAL with ambiguity resolution leaves **5 Hz** as the practical
ceiling (60% of budget). If you want 10 Hz:

- build GPS-only (`-DRTKPICO_ENABLE_GAL=OFF`) → 51 ms worst case, comfortable;
- and/or raise `clk_sys` — RP2350 runs reliably well above 150 MHz, and the
  cost here is very nearly linear in clock;
- and/or set `dynamics=0`;
- `-DRTKPICO_COPY_TO_RAM=ON` removes XIP cache misses from the filter, now
  that there is SRAM to spare.

ArduPilot does not need a high GPS rate — its EKF fuses GPS at 5 Hz happily —
so 5 Hz GPS+GAL is usually the better trade than 10 Hz GPS-only.

### Double precision

Doubles use the RP2350 DCP coprocessor
(`pico_set_double_implementation(target pico)`), which is the single most
important switch in the build — RTKLIB is double precision end to end.
Confirm it is linked with:

```bash
grep -A2 "__wrap___aeabi_dmul" build/pico/drone-show-controller.elf.map   # -> double_aeabi_dcp.S.o
```

Measured primitive costs (`pico/app/perf_probe.c`): `atan2` 301 cycles,
`eph2pos` 13.3 k cycles (89 µs) per satellite, a 20×20×20 `matmul` 490 k
cycles — about 61 cycles per double multiply-accumulate including loads and
index arithmetic. GCC 10's objdump mis-decodes the DCP encodings as legacy
Maverick coprocessor mnemonics (`cfstrd`/`cfldrd`); they are cp4 accesses and
are correct.

## MAVLink bridge

This is the earlier all-in-one firmware (`drone-show-controller`), with RTK,
Wi-Fi and lights on one Pico. The drone uses `rtk_gps` and the light bridge
instead.

The same Wi-Fi link carries MAVLink between a ground station / show controller
and the flight controller, and the RTK position reaches ArduPilot as
`GPS_INPUT` rather than NMEA.

```
 ground MAVLink server  <--UDP/Wi-Fi-->  Pico  <--UART, MAVLink2-->  ArduPilot
```

On the flight controller:

```
SERIAL2_PROTOCOL 2      # MAVLink2 on the port the Pico is wired to
SERIAL2_BAUD     115
GPS_TYPE         14     # MAV: position arrives as GPS_INPUT
```

This suits the Pico 2 W hwdef, where `UART0` is committed to the ELRS receiver
at 420 kbaud and PIO UARTs are restricted to GP16+, leaving exactly one wire
pair. `GPS_INPUT` also expresses what NMEA cannot: true RTK fixed/float fix
type, per-axis accuracy from the filter covariance, and GPS week/ms.

Traffic in both directions is forwarded **verbatim**. The bridge never
interprets mission or command messages — the mission protocol is stateful with
its own retries, and a middlebox that second-guesses it causes the failures it
is meant to prevent. It only frames traffic, so each datagram carries whole
messages, and learns the FC's system id from its heartbeats so injected
`GPS_INPUT` shares it.

### Not done yet

- **Mission verification** is by readback: have the ground station issue
  `MISSION_REQUEST_LIST` per drone and compare. That proves what the FC
  *stored*, not what crossed the wire. `MISSION_CHECKSUM` (id 53) is still in
  `development.xml`, not `common.xml`, so it is unavailable.
- **Synchronised start.** The intended mechanism is to send "start at GPS
  week/ms T" ahead of time and have each Pico fire `MAV_CMD_MISSION_START` at
  that instant from a hardware alarm — every unit already has RTK GPS time, so
  the fleet syncs to well under a millisecond regardless of Wi-Fi jitter. It
  must not be driven from the main loop, which `rtkpos()` blocks for ~107 ms.

### Safety notes

- The published velocity is gated. `estvel()` can leave `sol.rr[3..5]` stale if
  it fails to converge, and feeding the EKF a wrong velocity is far worse than
  feeding it none, so an implausible magnitude clears
  `GPS_INPUT_IGNORE_FLAG_VEL_*` rather than guessing.
- HDOP comes from real geometry via `dops()` over the satellites actually used,
  not a flattering constant — ArduPilot's arming checks read it.
- `alt` must be MSL but RTK gives ellipsoidal height. `MAV_GEOID_SEP` is a
  per-site constant, accurate to well under a centimetre over a show-sized
  area; a full geoid grid would cost ~60 KB of flash for no benefit.
- RTL and other failsafes travelling through the box that does the RTK compute
  is a coupling worth knowing about, substantially mitigated by ELRS on
  `SERIAL1` giving the FC an independent RC/GCS failsafe path.

### Testing

`test_mavlink` drives a simulated constellation through UBX, RTKLIB and the
bridge; `tools/check_mavlink.py` decodes the resulting `GPS_INPUT` with
pymavlink and compares it against the simulator's own truth, so a field-order,
unit or scaling error cannot pass silently. Current result: position within
**0.6 cm** and velocity within **0.000 m/s** of truth, `fix_type` 6 (RTK fixed).

`tools/gcs_probe.py` stands in for the ground station over UDP.
`tools/mavlink_wire.py` reprints the CRC_EXTRA values and field offsets from
pymavlink, which is where the constants in `mavlink_min.c` came from.

## Show lighting (WS2812B / SK6812 RGBW)

Skybrush authors light programs in Blender as **RGB**; the firmware converts to
RGB or RGBW at the driver. So receiving RGB and synthesising white loses
nothing, and a WS2812B strip is a faithful demo of an RGBW board.

Colour arrives as MAVLink `DEBUG_VECT` with `name = "rgb"` and x/y/z in 0..1
(show firmware `SHOW_LED0_TYPE 1`, `SHOW_LED0_CHAN` = the port the Pico is on).
It rides the MAVLink link that already exists, so lighting costs **no extra
wires**: 35 bytes per update, 875 B/s at 25 Hz, 7.6% of a 115200 link.

If the light stream stops for `SHOW_LED_TIMEOUT_MS`, the strip goes dark rather
than freezing on a stale colour.

### One timing set for both chips

WS2812B is 24-bit GRB, SK6812 RGBW is 32-bit GRBW, but their pulse windows
overlap. At a 20 MHz state-machine clock with 25 cycles per bit
(`T1=8 T2=6 T3=11`):

| | measured | WS2812B | SK6812 |
|---|---|---|---|
| T0H | 0.400 µs | 0.25–0.55 | 0.15–0.45 |
| T0L | 0.850 µs | 0.70–1.00 | 0.60–1.05 |
| T1H | 0.700 µs | 0.65–0.95 | 0.45–0.75 |
| T1L | 0.550 µs | 0.30–0.60 | 0.45–1.05 |

So changing chips is a configuration change, not a rewrite. Writing is
DMA-driven — a 30-LED frame is ~0.9 ms on the wire, which must not block a loop
that also runs `rtkpos()`.

### Bring-up without parts

`led_demo` runs two self-tests that need no LEDs and no instruments:

- **Wire format.** A second PIO state machine samples the pin the first one is
  driving (the pad's input buffer stays live), captures at 40 MHz via DMA, and
  checks pulse widths against the datasheet, then decodes the colour back.
- **Light path.** The PL011's internal loopback bit (`UARTCR.LBE`) ties TX to
  RX inside the peripheral, so a real `DEBUG_VECT` goes out a real UART and
  comes back through the frame parser and light decoder.

```
=== WS2812B / SK6812 driver bring-up ===
  T0H 0.400 us  T0L 0.850 us  T1H 0.700 us  T1L 0.550 us
  pixel 0 decoded 0x000FF0A5, expected 0x000FF0A5      RESULT: PASS
--- UART loopback: DEBUG_VECT "rgb" -> light command ---
  sent R32 G128 B192 ... decoded R 32 G128 B192        RESULT: PASS
```

### Breadboard wiring

```
GP16 --470R--> 74AHCT125 --> DIN     3.3 V direct is marginal: WS2812B wants
5V  --------------------- V+        ~0.7*VDD for a logic 1. It will work on the
GND --------------------- GND       bench and fail in the air.
                                     1000 uF across V+/GND at the strip.
```

Ground must be common with the Pico. At ~60 mA per LED at full white a few run
off USB; the driver defaults to brightness 64 for that reason.

## Known limitations

- Galileo I/NAV page encoding is not implemented in the simulator, so Galileo
  ephemerides are injected directly; the GPS satellites keep the full
  byte-level path under test.
- Simulated accuracy is idealised (no multipath correlation, no antenna phase
  centre, truth and estimator share an orbit model). The tests validate the
  pipeline and the numerics, not absolute field accuracy.
- GLONASS is off by default: FDMA needs per-receiver inter-channel bias
  calibration for single-frequency AR, and costs 24 more states.
