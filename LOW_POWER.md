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

1 in 8 is the limit because an ordinary RC receiver updates its outputs every 20 ms, and this stays near that. 1 in 16 doubles the delay and saves 2.6 mA at most. Below that nothing more is saved: the SYNC channel and the packet before each reply are always received.

Also, from `tests/power_test.c`: arming takes 48 ms at most (20 with every packet). The motors stop 224 to 256 ms after the link is lost, and drive again within 20 ms. With 5 % of the packets lost at random, 82 % are received and the oldest stick values are 40 ms old. Switches other than arm take up to 0.51 s.

Turned on after the board has been searching for over 2 minutes, the radio can take up to about a minute to connect. Turn the radio on first.

With telemetry 1:2 or 1:4 there is no room to sleep around the replies, so everything is received. Use 1:128. Replies heat the chip too, so fewer are better.

## How much is left to gain: the floors

**A simulation, not a measurement.** `tests/heat_sim.c` takes the packets from the real planner and the currents from tables 5-7 and 5-9 of the [ESP32-S3 datasheet](https://documentation.espressif.com/esp32-s3_datasheet_en.pdf), version 2.2. What is unknown (how long decoding takes, what stays on between packets, the voltage, the room) is drawn at random from a wide range. Draws that do not agree with villimikko's measurement on a real board (56 °C before, 49 °C after three changes) are thrown away. Of the 4000 that remain, the table shows the middle, and in brackets the range of 90 % of them. A sentence like "A is cooler than B" is only made when it holds in all 4000.

Degrees above the room, 250 Hz, connected, board in open air:

| Setting | Oldest stick values | Current | Above the room |
|---|---:|---:|---:|
| Every packet | 8 ms | 103 mA | 62 °C (51 to 74) |
| 1 in 4 | 20 ms | 86 mA | 52 °C (43 to 61) |
| **1 in 8, the default** | 36 ms | 84 mA | 50 °C (41 to 60) |
| 1 in 8, telemetry 1:128 | 36 ms | 81 mA | 48 °C (40 to 58) |
| ... and 80 MHz while waiting | 36 ms | 73 mA | 43 °C (35 to 52) |
| **... and 40 MHz while waiting** | 36 ms | 60 mA | **36 °C (29 to 44)** |
| 1 in 4, 1:128, 40 MHz while waiting | 20 ms | 65 mA | 39 °C (31 to 47) |
| **... and the radio off, where the board finds that cooler** | 36 ms | 44 mA | **26 °C (19 to 37)** |
| *Floor: receives nothing, 240 MHz* | - | 76 mA | 45 °C (37 to 54) |
| *Floor: receives nothing, 40 MHz* | - | 52 mA | 31 °C (24 to 38) |
| Searching without pauses | - | 123 mA | 74 °C (66 to 82) |

The degrees are scaled from the one reading of our own board (91 °C while searching, still rising). A closed robot next to a warm ESC is hotter than any of this. An earlier version of this page estimated lower temperatures (24 °C above the room at 1 in 8): it left out the frequency generator and was not checked against a measurement.

What holds in every draw:

- **Skipping packets has a floor** at 45 °C above the room, and 1 in 8 is close to it. 1 in 16 saves 2.6 mA at most and doubles the delay.
- **The clock while waiting beats any skipping.** 1 in 8 at 40 MHz is cooler than receiving nothing at all at 240 MHz. With it, even 1 in 4 is cooler than that, and quicker than the default.
- **Everything the receiver does** costs at most 14 mA above a waiting processor at 40 MHz. Lower than that floor is only a radio that is switched off, see below, or a sleeping chip, and then the motor signals and the radio's timing stop.
- No telemetry replies at all would save 3.2 mA at most. 500 Hz with the same delay is never cooler.
- **The frequency generator is the big unknown.** It stays on between packets. Switching it off could save anything between nothing and 33 mA. `RBRF` below measures it, and [the mode below](#the-whole-radio-off-between-packets) uses it.

### How short can a recording be, and how weak the signal?

`tests/range_test.c` decodes generated packets with noise. It uses the plain C decoder of the classic ESP32, because the ESP32-S3's own needs its vector instructions.

- 12 of the 13 recorded symbols are needed. So a recording can never be more than 8 % shorter.
- Half recordings lose nothing down to -92 dBm. They used to be on above -78 dBm only, now above -90. After a lost packet it records whole ones for a second, as before.
- Within 4 m of a radio at 10 mW the signal is -42 dBm in the open, and -82 dBm if the robot, a bad antenna angle and reflections take 40 dB. So the robot stays above the limit.
- With a Wi-Fi burst in every second packet, 4 % are lost at a strong signal. The planner then receives everything for a while.

### Does it drive worse?

`tests/heat_sim.c` also has a simple driver (0.2 s reaction) who keeps the robot pointed at a moving opponent. Compared with every packet, the mean error grows by 2.1 % at 1 in 4, 4.7 % at 1 in 8 and 10.4 % at 1 in 16.

## The slower clock

The fourth number of `RBLOW`. While both cores wait and the receiver is off, the processor runs at 80 MHz (`1`) or 40 MHz (`2`). It goes back to 240 before the receiver or the decoder starts. The voltage stays the same, so each switch is one register write.

At 40 MHz the processor runs from the crystal, and the bus and the flash slow down too. So the motor signals, the timer, the serial ports and the servo outputs now always count from the crystal.

Off by default, because a mistake here could cost packets or restart the board, and it has not run on one. The log shows how much of the time it was slow: `slow=`. `tests/clock_test.c` checks the switching with made-up registers.

## The whole radio off between packets

The fourth number of `RBLOW` set to `3`: 40 MHz while waiting, and the radio's frequency generator off too. Off by default. **This is the riskiest setting, and nobody knows yet whether it works.**

Always used, it would save 18 mA more at 1 in 8 (-3 to 27), but it would be hotter in 8 % of the draws (30 % at 1 in 4). The radio must come back before each packet, which costs about 110 mA for as long as it takes. Where the frequency generator draws little and the radio is slow, that is more than the pause saves.

**Can that be solved? Not by choosing pauses.** `tests/heat_sim.c` tries it: of the 329 hotter draws, even a perfect choice of pauses helps in 112 only, by 1.4 mA at most. In the other 217 every single pause costs more than it saves. There the best possible is not to use the mode.

**So the board measures it**, because nobody knows what the generator draws. Connected and not armed: 16 minutes with the radio on, then off, on, off, on for 8 minutes each. The end of each time off is compared with the times on before and after it, which cancels a steady drift. The sensor gives whole degrees, so a difference between averages can be wrong by one degree. Only more than one degree cooler, both times, counts. The result is stored.

In 40,000 simulated measurements, with other boards, rooms and sensors, it was never kept where it was hotter. It saves 11 °C at 1 in 8 (0 to 17) and 6 °C at 1 in 4 (0 to 14) compared with setting `2`. The price: a saving below about 5 °C can be missed.

So the firmware protects itself:

- Until the measurement has shown that it is cooler, it is never used while armed. Not cooler: it works like setting `2`. Send the `RBLOW` line again to measure again.
- A measurement holds for the same packet rate, and for as many or fewer packets and replies. If the radio later needs over 25 % longer to come back, it measures again.
- It measures how long the radio takes to come back, and starts that much earlier. If a pause is too short, the radio stays on.
- The first 64 pauses must go well with the arm switch off. Until then it is never used while armed.
- 8 lost packets in a row right after a pause end it, and so does a steady loss of more than 1 in 11. It then works like setting `2`.
- If it fails in the trial, not armed, the board stores setting `2` and restarts.

`tests/gen_test.c` checks these rules with a made-up radio: slow, uneven, dead after each pause, or with packets lost for other reasons. It cannot check whether the real radio comes back.

## Outside the chip

- **A capacitor does not help.** The heat comes from energy that the chip uses, and a capacitor only stores it and gives it back.
- **A small switching converter (buck, 3.3 V) might help much.** Many small boards make 3.3 V from 5 V with a linear regulator. That turns a third of the power into heat (1.7 of 5 V), close to the chip. A converter away from the board, feeding the 3.3 V pin, takes most of that heat elsewhere. Not tried. Check first which regulator your board has, and never connect USB or 5 V at the same time.

## Settings

Over USB, stored on the board, refused while armed:

| Command | Meaning |
|---|---|
| `RBLOW 8 8 1 0` | armed 1 in 8, not armed 1 in 8, pauses while searching, always 240 MHz. The default |
| `RBLOW 8 8 1 1` | the same with 80 MHz while waiting |
| `RBLOW 8 8 1 2` | the same with 40 MHz while waiting: cool, and the radio stays on |
| `RBLOW 8 8 1 3` | the same, and the whole radio off between packets, if the board finds that cooler: the coolest |
| `RBLOW 4 8 1 2` | armed 1 in 4, 40 MHz while waiting: quicker sticks, almost as cool |
| `RBLOW 4 8 1 0` | armed 1 in 4: quicker sticks |
| `RBLOW 1 1 0 0` | off: every packet, no pauses |
| `RBLOW?` | shows the setting |
| `RBLOG 1` | one line per second: temperature, share of time the receiver is on, packets. `RBLOG 0` stops it |
| `RBRF 180` | heat test, see step 6. Radio off, not armed. Restarts the board at the end |

Armed and not armed can be 1, 2, 4 or 8.

## Test on the board

You need Python with `pyserial`, a thermometer for the room, and the radio. **No battery, no ESC, no weapon.** Stay with the board for the whole test and unplug it if it passes 95 °C. The script tries to stop the board there, but that part has not been tried on a real one.

**1. Does it connect?** Install the firmware, bind it, set the radio to 250 Hz, Wide, telemetry 1:128. Then, with low power off so that only one thing is new:

```
RBLOW 1 1 0 0
RB?
```

`link_ms` must stay below 20 and the channels must follow the sticks. Then send `RBLOW 8 8 1 0` and look again: below 60. Then `RBLOW 8 8 1 1`, and last `RBLOW 8 8 1 2`: the same, and no restarts for 10 minutes each. In `RB?`, `errors` must stay 0. This firmware has never heard a radio yet, so stop here if it does not connect.

**2. How hot?** Same board, same spot, same USB port, radio on and 2 m away, arm switch off. Before each run leave the board unplugged for 30 minutes. Start the script, then plug the board in.

```
python tools/heat_log.py COM6 off1.csv --room 24 --low "1 1 0 0"
python tools/heat_log.py COM6 low1.csv --room 24 --low "8 8 1 0"
python tools/heat_log.py COM6 clock1.csv --room 24 --low "8 8 1 2"
python tools/heat_log.py COM6 off2.csv --room 24 --low "1 1 0 0"
python tools/heat_log.py COM6 low2.csv --room 24 --low "8 8 1 0"
python tools/heat_log.py COM6 clock2.csv --room 24 --low "8 8 1 2"
python tools/heat_log.py compare off1.csv low1.csv clock1.csv off2.csv low2.csv clock2.csv
```

Each run takes 15 minutes. Give the real room temperature each time. If 40 MHz fails, use `8 8 1 1` for the clock runs. Later, when the robot drives, try `4 8 1 2` and `8 8 1 2` and feel whether the difference matters.

**3. Is the sensor right?** After 30 minutes unplugged, the first value should be close to room temperature. Hot, compare it with a thermometer on the chip: the inside should read a few degrees more.

**4. The bad cases.** One more run each with `8 8 1 0`: radio off for the whole run (searching), and arm switch on.

**5. In the robot.** Body closed, first without ESC, then with it and the motors, weapon off.

**6. The frequency generator.** Radio off, robot not armed. Send `RBRF 180`. The receiver rests for 3 minutes, then the whole radio is off for 3 minutes, then it rests again. Compare the last `rest` value before with `first chip=`, the value right after the radio comes back. If the difference is more than about 5 °C and `wake_us` is below 2000, step 7 is worth trying. The sensor may show nonsense during `off`.

**7. The radio off between packets.** Only after steps 1 to 6. Arm switch off, radio on, then `RBLOW 8 8 1 3` and `RBLOG 1`. `gen=trial` must become `gen=measuring` within a few seconds, and after 20 to 50 minutes `gen=yes` or `gen=not_cooler`. `RBLOW?` shows how far it is (`done=`, in %). Do not arm, move the board or switch the radio off meanwhile: that starts the measurement again. `off=` is the share of time the radio is off, `wake=` the time it needs, in µs. If the board restarts and `RBLOW?` shows `clock=2`, it does not work on this board. Otherwise compare it with `8 8 1 2` as in step 2.

### Good enough when

- The two runs of each kind agree within about 3 °C. Otherwise something else changed.
- The chip stays below 80 °C in the closed robot for a fight and the wait before it.
- `lost` is no higher with low power than without.
- No restarts.

If `lost` rises with low power, the receiver probably needs longer to wake up after a long sleep. Try `TXREST 7 300`, which wakes it 300 µs earlier instead of 100. It is not stored.

## In the code

- `firmware/main/targets/esp32/low_power.h`: which packet next, when to receive everything, when to rest while searching. No hardware in it.
- `firmware/main/targets/esp32/low_power_io.h`: connects that to the receiver, and prints the log.
- `cpu_clock.h`: the slower clock. `gen_rest.h`: when the whole radio may be off.
- `elrs_cmd.h`: plans the next packet with `lp_plan()`, and waits for the last result before sleeping, so that the packet after a miss can still be caught.
- `telemetry.h`: packets slept through do not count as lost. Otherwise the radio would see a bad link and might raise its power.
- `tests/power_test.c`, `clock_test.c`, `gen_test.c`, `heat_sim.c`, `range_test.c`: all run by `tests/run.sh`; the command for each is in its first lines.
