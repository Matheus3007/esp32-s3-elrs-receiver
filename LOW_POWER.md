# Low power mode (ESP32-S3)

The chip gets hot because its receiver and decoder work all the time. With a good signal most of that work is not needed: the radio sends the stick positions 250 times per second, and a robot drives well with fewer. So the board sleeps through some packets on purpose.

**State: tested on a PC, not yet on a board.** No temperature with this mode has been measured.

## What it does

| Situation | Receives |
|---|---|
| Arm switch off | 1 packet in 8 |
| Armed, good signal | 1 packet in 4 |
| A packet is missed | every packet, for 8 to 256 packets; longer when misses keep coming |
| The arm switch changes | every packet, for the next 16 |
| Link lost while armed | searches without pauses for 5 minutes |
| Searching otherwise | 30 s without pauses, then 15 s on and 15 s off, after 2 minutes 15 s on and 30 s off |
| Chip at 85 °C or more | the radio's flight mode shows `HOT` (needs telemetry: `TXAUTO 1`); searching (unless lost while armed) goes to 15 s on, 30 s off at once |

It works at 250 and 500 Hz. The other rates receive everything, as before, but do pause while searching.

These packets are always received, whatever the mode: those on the SYNC channel, and the one just before a telemetry reply.

## What it costs

At 250 Hz with telemetry 1:64, calculated by `tests/power_test.c`. The test runs the real planning and arming code with made-up packets.

| | Low power | Every packet |
|---|---:|---:|
| Packets received, armed / not armed | 26 % / 16 % | 98 % |
| Disarming, longest | 28 ms | 16 ms |
| Arming, longest | 48 ms | 20 ms |
| Motors stop after the link is lost | 240 to 256 ms | up to 256 ms |
| Oldest stick values, 1 to 5 % of packets lost | 24 ms | 16 to 20 ms |
| Switches other than arm, longest | 0.26 s armed, 0.51 s not armed | 32 ms |

Turned on after the board has been searching for over 2 minutes, the radio can take up to about a minute to connect. Turn the radio on first.

With telemetry 1:2 or 1:4 there is no room to sleep around the replies, so everything is received. Use 1:64 or 1:128. Replies heat the chip too, so fewer are better.

## What to expect

villimikko's firmware already switches the receiver off between packets. Its notes say the receiver is off 71 % of the time at 250 Hz. This mode extends that, so the gain while connected is smaller than "a quarter of the packets" sounds. The largest gain should be in searching, where the receiver was always on: 91 °C and rising was measured that way.

What stays on: both processor cores at 240 MHz, the radio's frequency generator, and the board's own voltage regulator. If this mode is not enough, those are next, then a heatsink.

## Settings

Over USB, stored on the board, refused while armed:

| Command | Meaning |
|---|---|
| `RBLOW 4 8 1` | armed 1 in 4, not armed 1 in 8, pauses while searching. The default |
| `RBLOW 1 1 0` | off: every packet, no pauses |
| `RBLOW?` | shows the setting |
| `RBLOG 1` | one line per second: temperature, share of time the receiver is on, packets. `RBLOG 0` stops it |

Armed can be 1, 2 or 4. Not armed can be 1, 2, 4 or 8.

## Test on the board

You need Python with `pyserial`, a thermometer for the room, and the radio. **No battery, no ESC, no weapon.** Stay with the board for the whole test and unplug it if it passes 95 °C. The script tries to stop the board there, but that part has not been tried on a real one.

**1. Does it connect?** Install the firmware, bind it, set the radio to 250 Hz, Wide, telemetry 1:64. Then, with low power off so that only one thing is new:

```
RBLOW 1 1 0
RB?
```

`link_ms` must stay below 20 and the channels must follow the sticks. Then send `RBLOW 4 8 1` and look again: below 60. This firmware has never heard a radio yet, so stop here if it does not connect.

**2. How hot?** Same board, same spot, same USB port, radio on and 2 m away, arm switch off. Before each run leave the board unplugged for 30 minutes. Start the script, then plug the board in.

```
python tools/heat_log.py COM6 off1.csv --room 24 --low "1 1 0"
python tools/heat_log.py COM6 low1.csv --room 24 --low "4 8 1"
python tools/heat_log.py COM6 off2.csv --room 24 --low "1 1 0"
python tools/heat_log.py COM6 low2.csv --room 24 --low "4 8 1"
python tools/heat_log.py compare off1.csv low1.csv off2.csv low2.csv
```

Each run takes 15 minutes. Give the real room temperature each time. The setting is stored, so `off2` and `low2` also start with the right one after the first second.

**3. Is the sensor right?** After 30 minutes unplugged, the first value should be close to room temperature. Hot, compare it with a thermometer on the chip: the inside should read a few degrees more.

**4. The bad cases.** One more run each with `4 8 1`: radio off for the whole run (searching), and arm switch on.

**5. In the robot.** Body closed, first without ESC, then with it and the motors, weapon off.

### Good enough when

- The two runs of each kind agree within about 3 °C. Otherwise something else changed.
- The chip stays below 80 °C in the closed robot for a fight and the wait before it.
- `lost` is no higher with low power than without.
- No restarts.

If `lost` rises with low power, the receiver probably needs longer to wake up after a long sleep. Try `TXREST 7 300`, which wakes it 300 µs earlier instead of 100. It is not stored.

## In the code

- `firmware/main/targets/esp32/low_power.h`: which packet next, when to receive everything, when to rest while searching. No hardware in it.
- `firmware/main/targets/esp32/low_power_io.h`: connects that to the receiver, and prints the log.
- `elrs_cmd.h`: plans the next packet with `lp_plan()`, and waits for the last result before sleeping, so that the packet after a miss can still be caught.
- `telemetry.h`: packets slept through do not count as lost. Otherwise the radio would see a bad link and might raise its power.
- `tests/power_test.c`: `gcc -I../firmware/main/targets/esp32 power_test.c && ./a.out`
