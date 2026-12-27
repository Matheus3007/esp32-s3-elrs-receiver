# ReBot: one ESP32-S3 as receiver and motor controller

Based on villimikko's firmware for the ESP32-S3 (GPL-3.0). Added here: ExpressLRS 3.x, DShot, mixing, arming, failsafe and ESC telemetry.

**Experimental.** The logic is tested on a PC. An earlier build, without low power, ran on a board: motor signals were sent 500 times per second without errors, with no ESC connected. It did not hear a radio, and the chip reached 91 °C while searching, still rising. Nothing has been tried with a radio link, an ESC or a motor yet.

To cool it down there is now a [low power mode](LOW_POWER.md), on by default and not yet run on a board.

## Install

`release/rebot-s3.bin` is the complete image. It erases the binding and settings:

```
esptool --chip esp32s3 -p COM6 write-flash 0x0 release/rebot-s3.bin
```

`release/rebot-s3-app.bin` at `0x10000` updates the program and keeps them. `web/` is a page that does the same from a browser, and also binds. See [Flasher page](#flasher-page).

## Wiring

| ESP32-S3 | ESC plug |
|---|---|
| GPIO 4 | 1 (weapon) |
| GPIO 5 | 2 (drive) |
| GPIO 6 | 3 (spare weapon output, always stopped) |
| GPIO 7 | 4 (drive) |
| GPIO 2 | T (telemetry) |
| GND | - |

ESC `+` is **battery voltage, up to 26 V. Never connect it to the S3.** The S3's 5V pin needs a 5 V regulator. GPIO 10 to 13 are free for an IMU; 8 and 9 too, unless used as servo outputs with `TXOUT`.

## First test: no ESC, USB only

Open the board's serial port and type:

1. `BIND your binding phrase`, the same phrase as in the radio. Restart the board.
2. `TXVER?` should say 3.x. For a 4.x radio: `TXVER 4`, then restart.
3. `RB?` shows the state, all channels live, motor values, chip temperature and milliseconds since the last packet. Move each stick and switch to find its channel.
4. Leave it running and watch `chip=`, `link_ms=` and `errors=`.
5. `TXAUTO 1` turns on telemetry. The board then transmits, so its antenna must be fitted. Then watch the temperature again.

Use 250 Hz on the radio. 500, 150 and 50 Hz are supported too; the F and D rates, 333 Hz and 100 Hz are not with 3.x.

## Settings (stored, refused while armed)

| Command | Meaning | Default |
|---|---|---|
| `RBCH steer throttle weapon` | channels, 1 to 4 | `1 2 3` |
| `RBREV steer throttle left right` | 1 reverses | `0 0 0 0` |
| `RBESC left right weapon` | ESC numbers; drives 2 and 4, weapon 1 or 3 | `2 4 1` |
| `RBMAX drive weapon` | percent | `100 100` |
| `RBPOLES drive weapon` | motor magnets, for the RPM display | `14 14` |

`RBLOW`, `RBLOG` and `RBRF` are in [LOW_POWER.md](LOW_POWER.md).

## How it behaves

- Arm switch: **channel 5**, always. After power-on it must be seen OFF once.
- Arming needs both drive sticks centred and the weapon stick at zero.
- Switch off (two packets), or no good packet for 250 ms: all four motors get 0.
- Link back with the switch still on: the drives work again at once. The weapon waits until its stick has been at zero.
- If the program hangs, the signal stops, and AM32 stops the motors after 0.5 s.
- "Stopped" means no drive. The weapon still coasts, because brake on stop is off.

## Tests

`tests/robot_test.c`: motor logic. `tests/power_test.c`, `clock_test.c`, `heat_sim.c`, `range_test.c`: low power. `tests/ota3/run.sh <ExpressLRS 3.5.5 folder>`: our side against the real 3.5.5 transmitter code. `tests/run.sh`: the original tests.

## Flasher page

To try it on your own computer, copy the images next to the page and open <http://localhost:8000> in Chrome or Edge:

```
mkdir -p /tmp/flasher && cp -r web/. release/*.bin /tmp/flasher && cd /tmp/flasher && python3 -m http.server
```

To publish it: merge to `main` and set GitHub, Settings, Pages, Source to "GitHub Actions". `.github/workflows/pages.yml` does the rest. The page is then public.
