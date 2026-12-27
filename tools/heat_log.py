#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Logs the chip temperature once a second and compares runs. Needs pyserial.

  heat_log.py COM6 off1.csv --low "1 1 0 0" --room 24        15 minutes without low power
  heat_log.py COM6 low1.csv --low "8 8 1 0" --room 24        the same with it
  heat_log.py compare off1.csv low1.csv ...

Start every run with the board at room temperature: unplugged for 30 minutes. Start this first, then plug the board in.
At --limit (95 C) it stops the board. Never leave the board alone.
"""
import argparse, csv, re, sys, time

MARKS = (1, 3, 5, 10, 15, 20, 30)
FIELDS = ["s", "chip", "room", "state", "link", "hz", "every", "rx", "dec", "good", "missed", "slept", "boosts", "full", "link_ms", "tx", "gap_us", "frames", "slow", "reset", "off", "wake"]


def parse(line):
    """'RBL ms=1 chip=40 state=ARM W0 link=1 ...' as a dictionary, or None."""
    if not line.startswith("RBL ms="):
        return None
    d = dict(re.findall(r"(\w+)=(.*?)(?= \w+=|$)", line[4:]))
    return d if "chip" in d and "reset" in d else None


def stop(port):
    """Into the chip's own loader, as esptool does over this USB port: the program and the radio stop."""
    try:
        for dtr, rts in ((False, False), (True, False), (True, True), (False, True), (False, False)):
            port.dtr = dtr
            port.rts = rts
            time.sleep(0.1)
        return True
    except OSError:
        return False


def connect(name):
    import serial
    print("waiting for the board on", name, "- plug it in now")
    while True:
        port = serial.Serial()
        port.port, port.baudrate, port.timeout, port.dtr, port.rts = name, 115200, 0.2, False, False
        try:
            port.open()
            return port
        except (serial.SerialException, OSError):
            time.sleep(0.2)


def ask(port, command, answer, tries=8):
    for _ in range(tries):
        port.write((command + "\n").encode())
        end = time.time() + 1
        while time.time() < end:
            line = port.readline().decode("latin1").strip()
            if line.startswith(answer):
                return line
    raise SystemExit(f"no answer to {command}: is this firmware on the board, and is it bound?")


def record(a):
    port = connect(a.port)
    start, last, first_ms, n = time.time(), None, None, 0
    if a.low:
        r = ask(port, "RBLOW " + a.low, "RB")
        if not r.startswith("RBOK"):
            raise SystemExit(r)
    print(ask(port, "RBLOW?", "RBL cfg"))
    ask(port, "RBLOG 1", "RBOK")
    with open(a.file, "w", newline="") as f:
        out = csv.DictWriter(f, FIELDS, extrasaction="ignore")
        out.writeheader()
        while time.time() - start < a.minutes * 60:
            d = parse(port.readline().decode("latin1").strip())
            if not d:
                if last and time.time() - last > 10:
                    print("nothing for 10 s: board gone, restarted or without a binding")
                    break
                continue
            last, ms = time.time(), int(d["ms"])
            if first_ms is not None and ms < first_ms:
                print("the board restarted, reason", d["reset"])
                break
            first_ms = ms
            d.update(s=round(ms / 1000), room=a.room)
            out.writerow(d)
            f.flush()
            n += 1
            if n % 10 == 1:
                print(f"{d['s']:>5} s  {d['chip']:>3} C  {d['state']:<10} link={d['link']} 1 in {d['every']}  receiver on {d['rx']} %  good={d['good']} missed={d['missed']}", flush=True)
            if int(d["chip"]) >= a.limit:
                print(f"{d['chip']} C: TOO HOT. UNPLUG THE BOARD NOW.")
                a.keep_on = False
                break
    if not a.keep_on:
        print("board stopped, so that it cools down. Unplug it before the next run." if stop(port) else "could not stop the board: unplug it.")
    port.close()
    compare([a.file])


def load(name):
    with open(name, newline="") as f:
        return [{k: v if k == "state" else float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def mean(rows, key):
    return sum(r.get(key, 0) for r in rows) / len(rows)


def compare(files):
    runs = [(name, load(name)) for name in files]
    runs = [(name, rows) for name, rows in runs if rows]
    if not runs:
        print("no data")
        return 1
    print("\nDegrees above the room, inside the chip")
    print(f"{'':<20}" + "".join(f"{str(m) + ' min':>9}" for m in MARKS) + f"{'hottest':>9}  start")
    for name, rows in runs:
        cells = ""
        for m in MARKS:
            near = [r for r in rows if abs(r["s"] - m * 60) <= 5]
            cells += f"{mean(near, 'chip') - near[0]['room']:9.1f}" if near else f"{'-':>9}"
        print(f"{name[-20:]:<20}{cells}{max(r['chip'] for r in rows) - rows[0]['room']:9.1f}  {rows[0]['chip'] - rows[0]['room']:+.0f}")
    print("\nWhile connected")
    print(f"{'':<20}{'share':>9}{'rx on':>9}{'decoder':>9}{'slow clk':>9}{'radio off':>10}{'good/s':>9}{'lost':>9}{'worst gap':>11}")
    for name, rows in runs:
        up = [r for r in rows if r["link"]]
        if not up:
            print(f"{name[-20:]:<20}{'0 %':>9}   searching: receiver on {mean(rows, 'rx'):.0f} %")
            continue
        good, missed = sum(r["good"] for r in up), sum(r["missed"] for r in up)
        print(f"{name[-20:]:<20}{100 * len(up) / len(rows):7.0f} %{mean(up, 'rx'):7.0f} %{mean(up, 'dec'):7.0f} %{mean(up, 'slow'):7.0f} %{mean(up, 'off'):8.0f} %{good / len(up):9.0f}{100 * missed / max(good + missed, 1):7.1f} %{max(r['link_ms'] for r in up):8.0f} ms")
    for name, rows in runs:
        if abs(rows[0]["chip"] - rows[0]["room"]) > 8:
            print(f"\n{name}: started {rows[0]['chip'] - rows[0]['room']:+.0f} C from room temperature. Do not compare it with the others.")
    return 0


if __name__ == "__main__":
    if sys.argv[1:2] == ["compare"]:
        sys.exit(compare(sys.argv[2:]))
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("port")
    p.add_argument("file")
    p.add_argument("--room", type=float, required=True, help="room temperature, C")
    p.add_argument("--low", help='low power setting for this run, for example "8 8 1 0"; stored on the board')
    p.add_argument("--minutes", type=float, default=15)
    p.add_argument("--limit", type=int, default=95)
    p.add_argument("--keep-on", action="store_true", help="leave the board running at the end")
    record(p.parse_args())
