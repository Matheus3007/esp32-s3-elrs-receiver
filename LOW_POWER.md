# Low power mode (ESP32-S3)

The chip gets hot because its receiver and decoder work all the time. With a good signal most of that work is not needed: the radio sends the stick positions 250 times per second, and a robot drives well with fewer. So the board sleeps through some packets on purpose.

**State: tested on a PC, not yet on a board.** No temperature with this mode has been measured.

## What it does

| Situation | Receives |
|---|---|
| Arm switch off | 1 packet in 8 |
| Armed, good signal | 1 packet in 8 |
| A packet is missed | every packet, for 8 to 256 packets; longer when misses keep coming |
| The arm switch changes | every packet, for the next 16 |
| Link lost while armed | searches without pauses for 5 minutes |
| Searching otherwise | 30 s without pauses, then 15 s on and 15 s off, after 2 minutes 15 s on and 30 s off |
| Chip at 85 °C or more | the radio's flight mode shows `HOT` (needs telemetry: `TXAUTO 1`); searching (unless lost while armed) goes to 15 s on, 30 s off at once |

It works at 250 and 500 Hz. The other rates receive everything, as before, but do pause while searching.

These packets are always received, whatever the mode: those on the SYNC channel, and the one just before a telemetry reply.

## What it costs

At 250 Hz with telemetry 1:64 and a good signal, calculated on a PC with the real planning and arming code and made-up packets:

| Setting while armed | Packets received | Stick values, average age | Oldest | Disarming, longest |
|---|---:|---:|---:|---:|
| Every packet | 98 % | 4 ms | 8 ms | 16 ms |
| 1 in 2 | 51 % | 6 ms | 12 ms | 20 ms |
| 1 in 4 | 26 % | 10 ms | 20 ms | 28 ms |
| **1 in 8, the default** | 16 % | 17 ms | 36 ms | 44 ms |
| 1 in 16, not offered | 10 % | 31 ms | 68 ms | 76 ms |

1 in 8 is the limit because an ordinary RC receiver updates its outputs every 20 ms, and this stays near that. 1 in 16 doubles the delay and saves about 1 mA. Below that nothing more is saved: the SYNC channel and the packet before each reply are always received.

Also, from `tests/power_test.c`: arming takes 48 ms at most (20 with every packet). The motors stop 224 to 256 ms after the link is lost, and drive again within 20 ms. With 5 % of the packets lost at random, 82 % are received and the oldest stick values are 40 ms old. Switches other than arm take up to 0.51 s.

Turned on after the board has been searching for over 2 minutes, the radio can take up to about a minute to connect. Turn the radio on first.

With telemetry 1:2 or 1:4 there is no room to sleep around the replies, so everything is received. Use 1:128. Replies heat the chip too, so fewer are better.

## How much is left to gain

**An estimate, not a measurement.** It adds up typical currents from tables 5-7 and 5-9 of the [ESP32-S3 datasheet](https://documentation.espressif.com/esp32-s3_datasheet_en.pdf), version 2.2:

- Both cores waiting: 33 to 48 mA at 240 MHz, 22 to 36 mA at 80 MHz, depending on what else is on. 40 and 29.5 are used here.
- Receiver on: 88 mA with the cores waiting, so about 55 mA for the receiver alone.
- One core busy: 18 to 40 mA more.
- Sending: up to 340 mA. A reply takes about 1.3 % of the time at 1:64, so 4 mA on average.

villimikko measured the receiver on for 29 % of the time with every packet, because with a strong signal only half of each packet is recorded. How busy the cores are is a guess: 30 mA with every packet.

| | Waiting | Receiver | Decoding | Replies | Total |
|---|---:|---:|---:|---:|---:|
| Searching without pauses | 40 | 55 | 45 | 0 | 140 mA |
| Connected, every packet | 40 | 16 | 30 | 4 | 90 mA |
| 1 in 4 | 40 | 4 | 8 | 4 | 56 mA |
| **1 in 8** | 40 | 3 | 5 | 4 | **52 mA** |
| **1 in 8 with the 80 MHz clock** | 31 | 3 | 5 | 4 | **43 mA** |
| Floor: receives nothing, 240 MHz | 40 | 0 | 0 | 0 | 40 mA |
| Floor: receives nothing, 80 MHz | 29.5 | 0 | 0 | 0 | 30 mA |

So skipping packets can save at most 50 of the 90 mA, and 1 in 8 already gets 38 of them. What remains is mostly the chip being on at all, which is why the slower clock is worth more than skipping further.

In degrees, using the one reading of our own board (91 °C while searching, taken as 65 °C above the room at 140 mA), that is roughly 42 °C above the room with every packet, 24 at 1 in 8, and 20 with the 80 MHz clock. In a 25 °C room: 67, 49 and 45 °C. **Expect errors of 10 °C or more**: that reading was still rising, and the frequency generator, which stays on between packets, is not in the datasheet as a separate figure. A closed robot next to a warm ESC is hotter than any of this.

Only the board test can prove it.

Ideas left, all needing the board to try: switch off the frequency generator during the longer pauses, run at 40 MHz while waiting (this also slows the clock of the motor signals and USB), a lower transmit power, a more efficient 3.3 V supply than the board's linear regulator.

## The 80 MHz clock

The fourth number of `RBLOW`. While both cores wait and the receiver is off, the processor runs at 80 MHz; it goes back to 240 before any work starts. The voltage stays the same, so the switch is one register write. Off by default, because a mistake here could cost packets or restart the board, and it has not run on one. The log shows how much of the time it was slow: `slow=`.

## Settings

Over USB, stored on the board, refused while armed:

| Command | Meaning |
|---|---|
| `RBLOW 8 8 1 0` | armed 1 in 8, not armed 1 in 8, pauses while searching, always 240 MHz. The default |
| `RBLOW 8 8 1 1` | the same with the 80 MHz clock while waiting: the coolest |
| `RBLOW 4 8 1 0` | armed 1 in 4: quicker sticks |
| `RBLOW 1 1 0 0` | off: every packet, no pauses |
| `RBLOW?` | shows the setting |
| `RBLOG 1` | one line per second: temperature, share of time the receiver is on, packets. `RBLOG 0` stops it |

Armed and not armed can be 1, 2, 4 or 8.

## Test on the board

You need Python with `pyserial`, a thermometer for the room, and the radio. **No battery, no ESC, no weapon.** Stay with the board for the whole test and unplug it if it passes 95 °C. The script tries to stop the board there, but that part has not been tried on a real one.

**1. Does it connect?** Install the firmware, bind it, set the radio to 250 Hz, Wide, telemetry 1:128. Then, with low power off so that only one thing is new:

```
RBLOW 1 1 0 0
RB?
```

`link_ms` must stay below 20 and the channels must follow the sticks. Then send `RBLOW 8 8 1 0` and look again: below 60. Last, `RBLOW 8 8 1 1`: the same, and no restarts for 10 minutes. This firmware has never heard a radio yet, so stop here if it does not connect.

**2. How hot?** Same board, same spot, same USB port, radio on and 2 m away, arm switch off. Before each run leave the board unplugged for 30 minutes. Start the script, then plug the board in.

```
python tools/heat_log.py COM6 off1.csv --room 24 --low "1 1 0 0"
python tools/heat_log.py COM6 low1.csv --room 24 --low "8 8 1 0"
python tools/heat_log.py COM6 clock1.csv --room 24 --low "8 8 1 1"
python tools/heat_log.py COM6 off2.csv --room 24 --low "1 1 0 0"
python tools/heat_log.py COM6 low2.csv --room 24 --low "8 8 1 0"
python tools/heat_log.py COM6 clock2.csv --room 24 --low "8 8 1 1"
python tools/heat_log.py compare off1.csv low1.csv clock1.csv off2.csv low2.csv clock2.csv
```

Each run takes 15 minutes. Give the real room temperature each time. Later, when the robot drives, try `4 8 1 0` and `8 8 1 0` and feel whether the difference matters.

**3. Is the sensor right?** After 30 minutes unplugged, the first value should be close to room temperature. Hot, compare it with a thermometer on the chip: the inside should read a few degrees more.

**4. The bad cases.** One more run each with `8 8 1 0`: radio off for the whole run (searching), and arm switch on.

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
- `cpu_clock.h`: the 80 MHz clock.
- `elrs_cmd.h`: plans the next packet with `lp_plan()`, and waits for the last result before sleeping, so that the packet after a miss can still be caught.
- `telemetry.h`: packets slept through do not count as lost. Otherwise the radio would see a bad link and might raise its power.
- `tests/power_test.c`: `gcc -I../firmware/main/targets/esp32 power_test.c && ./a.out`
