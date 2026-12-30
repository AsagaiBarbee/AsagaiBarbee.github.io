#!/usr/bin/env python3
"""AERIS ground station: runs on a laptop (USB link) or a Raspberry Pi 5 (UART link).

Receives CRC-16 telemetry from the ESP32, logs it to CSV, detects link
timeouts, injects faults (including a real power cut on sensor A through
GPIO23), and runs the automated test suite that produces the evidence
for the portfolio site.

    python3 aeris.py log                 # live status + CSV log
    python3 aeris.py test                # run every test, write results/
    python3 aeris.py test --only power_cut spike
    python3 aeris.py power off|on        # manual sensor-A power control
    python3 aeris.py send "INJ B STUCK"  # send one raw command

Requires: pyserial (`pip install pyserial`). On a Raspberry Pi 5, gpiozero is
also used for the automatic power-cut test and fault-line timing
(`sudo apt install python3-serial python3-gpiozero`). On a laptop, the
power-cut test asks you to pull sensor A's VCC wire by hand.
"""
import argparse
import csv
import json
import os
import statistics
import sys
import threading
import time
from datetime import datetime

import serial

try:
    from gpiozero import DigitalInputDevice, OutputDevice
except Exception:  # not on a Pi: power-cut test is skipped
    DigitalInputDevice = OutputDevice = None

# Laptop ground station: the ESP32's USB port (check Device Manager -> Ports).
# Raspberry Pi 5 ground station: the GPIO UART.
PORT = "COM7" if os.name == "nt" else "/dev/ttyAMA0"
BAUD = 115200
POWER_PIN = 23          # BCM numbering, physical pin 16 -> sensor A VCC
FAULT_LINE_PIN = 24     # BCM, physical pin 18 <- ESP32 GPIO19 (HIGH = A isolated)
LINK_TIMEOUT_S = 0.5    # telemetry is 10 Hz, so 5 missed frames = link lost
PING_PERIOD_S = 0.2

FIELDS = ["pi_time", "seq", "ms", "tA", "tB", "tC", "health", "mask", "out",
          "state", "failovers", "latency_ms", "last"]


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE, identical to firmware crc16.h."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_command(text: str) -> bytes:
    body = text.encode()
    return b"!" + body + b"*%04X\n" % crc16(body)


class CRCError(ValueError):
    pass


def parse_frame(line: str):
    """Return (kind, fields) for a valid frame, raise CRCError otherwise."""
    if not line.startswith("$") or "*" not in line:
        raise CRCError("unframed: " + line[:40])
    body, _, tail = line[1:].rpartition("*")
    try:
        want = int(tail[:4], 16)
    except ValueError:
        raise CRCError("bad crc field")
    if crc16(body.encode(errors="replace")) != want:
        raise CRCError("crc mismatch")
    parts = body.split(",")
    return parts[0], parts[1:]


def num(x):
    return None if x == "nan" else float(x)


class Link:
    """Serial link to the ESP32: reader thread, pinger, CSV logger."""

    def __init__(self, port, baud, csv_path=None):
        # Open without toggling DTR/RTS: on the ESP32's USB port those lines
        # drive EN/BOOT, and toggling them would reset or stall the board.
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, 0.05
        self.ser.write_timeout = 1.0
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.lock = threading.Lock()
        self.tx_lock = threading.Lock()
        self.frames = []          # every valid AER frame (dicts)
        self.boots = []           # (pi_time, reason)
        self.crc_errors = 0
        self.last_rx = time.monotonic()
        self.link_up = True
        self.link_events = []     # (pi_time, "LOST"|"RESTORED")
        self.running = True
        self.csv_file = open(csv_path, "w", newline="") if csv_path else None
        self.csv = csv.writer(self.csv_file) if self.csv_file else None
        if self.csv:
            self.csv.writerow(FIELDS)
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._pinger, daemon=True).start()
        threading.Thread(target=self._watch_link, daemon=True).start()

    def send(self, text):
        # The pinger thread and the test thread both send. On Windows two
        # concurrent writes share one overlapped I/O structure and can report
        # a bogus "Write timeout", so writes are serialised and retried.
        data = make_command(text)
        with self.tx_lock:
            for attempt in range(3):
                try:
                    self.ser.write(data)
                    self.ser.flush()
                    return
                except serial.SerialTimeoutException:
                    if attempt == 2:
                        raise
                    time.sleep(0.05)

    def _pinger(self):
        while self.running:
            try:
                self.send("PING")
            except serial.SerialException:
                pass
            time.sleep(PING_PERIOD_S)

    def _watch_link(self):
        while self.running:
            now = time.monotonic()
            with self.lock:
                silent = now - self.last_rx
                if self.link_up and silent > LINK_TIMEOUT_S:
                    self.link_up = False
                    self.link_events.append((now, "LOST"))
            time.sleep(0.01)

    def _reader(self):
        buf = b""
        while self.running:
            chunk = self.ser.read(256)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line:
                    self._handle(line)

    def _handle(self, line):
        now = time.monotonic()
        if not line.startswith("$"):
            return  # debug output ('#'), boot ROM text: not telemetry frames
        try:
            kind, f = parse_frame(line)
        except CRCError:
            with self.lock:
                self.crc_errors += 1
            return
        with self.lock:
            self.last_rx = now
            if not self.link_up:
                self.link_up = True
                self.link_events.append((now, "RESTORED"))
            if kind == "BOOT":
                self.boots.append((now, f[0]))
            elif kind == "AER" and len(f) == 12:
                fr = {
                    "pi_time": now, "seq": int(f[0]), "ms": int(f[1]),
                    "t": [num(f[2]), num(f[3]), num(f[4])], "health": f[5],
                    "mask": int(f[6]), "out": num(f[7]), "state": f[8],
                    "failovers": int(f[9]), "latency_ms": int(f[10]), "last": f[11],
                }
                self.frames.append(fr)
                if self.csv:
                    self.csv.writerow([f"{now:.3f}"] + f)

    def latest(self):
        with self.lock:
            return self.frames[-1] if self.frames else None

    def wait_for(self, pred, timeout):
        """Wait for a new frame matching pred. Returns the frame or None."""
        with self.lock:
            start = len(self.frames)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                for fr in self.frames[start:]:
                    if pred(fr):
                        return fr
                start = len(self.frames)
            time.sleep(0.005)
        return None

    def frames_since(self, t0):
        with self.lock:
            return [f for f in self.frames if f["pi_time"] >= t0]

    def close(self):
        self.running = False
        time.sleep(0.1)
        if self.csv_file:
            self.csv_file.close()
        self.ser.close()


# ---------------------------------------------------------------- tests --

def in_vote(fr, i):
    return bool(fr["mask"] & (1 << i))


def ensure_nominal(link, timeout=5.0):
    link.send("CLEAR")
    return link.wait_for(lambda f: f["state"] == "NOMINAL", timeout) is not None


def count_transitions(frames, i):
    exc = rej = 0
    for a, b in zip(frames, frames[1:]):
        if in_vote(a, i) and not in_vote(b, i):
            exc += 1
        if not in_vote(a, i) and in_vote(b, i):
            rej += 1
    return exc, rej


def inject_and_recover(link, sensor, mode, code, name, expect_ms):
    i = "ABC".index(sensor)
    t0 = time.monotonic()
    link.send(f"INJ {sensor} {mode}")
    fr = link.wait_for(lambda f: not in_vote(f, i), 5.0)
    if not fr:
        return {"passed": False, "notes": f"sensor {sensor} was never excluded"}
    detected = fr["health"][i] == code
    window = link.frames_since(t0)
    leaked = any(f["out"] is not None and f["out"] > 85 for f in window)
    others_ok = all(in_vote(fr, j) for j in range(3) if j != i)
    link.send("CLEAR")
    t_clear = time.monotonic()
    back = link.wait_for(lambda f: in_vote(f, i) and f["state"] == "NOMINAL", 5.0)
    rejoin_s = (back["pi_time"] - t_clear) if back else None
    passed = detected and not leaked and others_ok and back is not None
    return {
        "passed": passed,
        "device_latency_ms": fr["latency_ms"],
        "end_to_end_ms": round((fr["pi_time"] - t0) * 1000),
        "rejoin_s": round(rejoin_s, 2) if rejoin_s else None,
        "notes": f"{name}: health={fr['health']} state={fr['state']} "
                 f"output_valid={fr['out'] is not None} invalid_leaked={leaked}",
        "_expect_ms": expect_ms,
    }


def t_normal(link, power):
    t0 = time.monotonic()
    crc0 = link.crc_errors
    time.sleep(5)
    fr = link.frames_since(t0)
    outs = [f["out"] for f in fr if f["out"] is not None]
    ok = bool(fr) and all(f["state"] == "NOMINAL" and f["mask"] == 7 for f in fr)
    rate = len(fr) / 5.0
    return {
        "passed": ok and link.crc_errors == crc0 and rate >= 9,
        "notes": f"{len(fr)} frames ({rate:.1f} Hz), all NOMINAL={ok}, "
                 f"output {statistics.mean(outs):.2f} C +/- {statistics.pstdev(outs):.3f}" if outs else "no output",
    }


def t_power_cut_manual(link):
    """Laptop ground station: the operator pulls sensor A's VCC wire by hand."""
    print("\n  >>> Pull sensor A's VCC wire out now (30 s)...")
    fr = link.wait_for(lambda f: not in_vote(f, 0), 30.0)
    if not fr:
        return {"passed": False, "notes": "sensor A was never excluded (wire not pulled?)"}
    window = link.frames_since(fr["pi_time"] - 1.0)
    gap = any(f["out"] is None for f in window)
    ok = fr["health"][0] in ("N", "T") and fr["state"] == "DEGRADED" and not gap
    print("  >>> Plug sensor A's VCC wire back in (30 s)...")
    t_on = time.monotonic()
    back = link.wait_for(lambda f: in_vote(f, 0) and f["state"] == "NOMINAL", 30.0)
    return {
        "passed": ok and back is not None,
        "device_latency_ms": fr["latency_ms"],
        "rejoin_s": round(back["pi_time"] - t_on, 2) if back else None,
        "notes": f"real power cut by hand (VCC wire pulled); health={fr['health']} "
                 f"state={fr['state']}; output gap={gap}",
    }


def t_power_cut_soft(link):
    """Laptop ground station: the ESP32 silences sensor A (INJ A DEAD), so the
    fault path is the same one a real power cut takes: no fresh samples,
    timeout, exclusion, failover."""
    t0 = time.monotonic()
    link.send("INJ A DEAD")
    fr = link.wait_for(lambda f: not in_vote(f, 0), 3.0)
    if not fr:
        link.send("CLEAR")
        return {"passed": False, "notes": "sensor A was never excluded"}
    window = link.frames_since(t0)
    gap = any(f["out"] is None for f in window)
    ok = fr["state"] == "DEGRADED" and not gap
    time.sleep(1.0)
    t_on = time.monotonic()
    link.send("CLEAR")
    back = link.wait_for(lambda f: in_vote(f, 0) and f["state"] == "NOMINAL", 5.0)
    return {
        "passed": ok and back is not None,
        "device_latency_ms": fr["latency_ms"],
        "end_to_end_ms": round((fr["pi_time"] - t0) * 1000),
        "rejoin_s": round(back["pi_time"] - t_on, 2) if back else None,
        "notes": f"sensor A silenced in firmware (INJ A DEAD); health={fr['health']} "
                 f"state={fr['state']}; output gap={gap}",
    }


MANUAL_POWER_CUT = False  # set by --manual-power-cut


def t_power_cut(link, power):
    if power is None:
        return t_power_cut_manual(link) if MANUAL_POWER_CUT else t_power_cut_soft(link)
    # Independent timing: the ESP32 raises its fault line the moment sensor A
    # leaves the vote; the Pi timestamps that edge against its own power cut.
    edge = {}
    line = None
    if DigitalInputDevice is not None:
        try:
            line = DigitalInputDevice(FAULT_LINE_PIN, pull_up=False)
            line.when_activated = lambda: edge.setdefault("t", time.monotonic())
        except Exception:
            line = None
    t0 = time.monotonic()
    power.off()
    fr = link.wait_for(lambda f: not in_vote(f, 0), 3.0)
    hw_ms = round((edge["t"] - t0) * 1000) if "t" in edge else None
    if line is not None:
        line.close()
    if not fr:
        power.on()
        return {"passed": False, "notes": "sensor A never excluded"}
    window = link.frames_since(t0)
    gap = any(f["out"] is None for f in window)
    ok = fr["health"][0] == "N" and fr["state"] == "DEGRADED" and not gap
    time.sleep(1.0)
    t_on = time.monotonic()
    power.on()
    back = link.wait_for(lambda f: in_vote(f, 0) and f["state"] == "NOMINAL", 5.0)
    return {
        "passed": ok and back is not None,
        "device_latency_ms": fr["latency_ms"],
        "end_to_end_ms": hw_ms if hw_ms is not None else round((fr["pi_time"] - t0) * 1000),
        "rejoin_s": round(back["pi_time"] - t_on, 2) if back else None,
        "notes": f"real power cut via GPIO{POWER_PIN}; "
                 + (f"isolation timed on fault line GPIO{FAULT_LINE_PIN}: {hw_ms} ms; " if hw_ms is not None
                    else "fault line not wired, end-to-end timed from telemetry; ")
                 + f"output gap={gap}; state={fr['state']}",
    }


def t_invalid(link, power):
    return inject_and_recover(link, "A", "RANGE", "R", "out-of-range 150 C", 0)


def t_spike(link, power):
    return inject_and_recover(link, "B", "SPIKE", "S", "+20 C spike", 0)


def t_stuck(link, power):
    return inject_and_recover(link, "C", "STUCK", "K", "frozen sensor", 1000)


def t_drift(link, power):
    return inject_and_recover(link, "A", "DRIFT", "D", "1 C/s drift", 2000)


def t_chatter(link, power):
    before = link.latest()  # include the last pre-fault frame so the exclusion is counted
    t0 = time.monotonic()
    link.send("INJ A FLICKER")
    time.sleep(3)
    exc, rej = count_transitions([before] + link.frames_since(t0), 0)
    link.send("CLEAR")
    t_clear = time.monotonic()
    back = link.wait_for(lambda f: in_vote(f, 0), 5.0)
    return {
        "passed": exc == 1 and rej == 0 and back is not None,
        "rejoin_s": round(back["pi_time"] - t_clear, 2) if back else None,
        "notes": f"3 s of flicker: {exc} exclusion(s), {rej} rejoin(s) (want 1 and 0)",
    }


def t_crc(link, power):
    before = link.crc_errors
    n0 = len(link.frames)
    link.send("BITFLIP 5")
    time.sleep(2)
    caught = link.crc_errors - before
    return {
        "passed": caught == 5,
        "notes": f"5 frames corrupted after CRC, {caught} rejected by CRC check, "
                 f"{len(link.frames) - n0} clean frames accepted",
    }


def t_comms(link, power):
    ev0 = len(link.link_events)
    t0 = time.monotonic()
    link.send("MUTE 2000")
    end = time.monotonic() + 4
    lost = restored = None
    while time.monotonic() < end and restored is None:
        for t, kind in link.link_events[ev0:]:
            if kind == "LOST" and lost is None:
                lost = t
            if kind == "RESTORED" and lost is not None:
                restored = t
        time.sleep(0.01)
    detect_ms = round((lost - t0) * 1000) if lost else None
    return {
        "passed": lost is not None and restored is not None,
        "end_to_end_ms": detect_ms,
        "rejoin_s": round(restored - t0, 2) if restored else None,
        "notes": f"link silent for 2 s; timeout set at {int(LINK_TIMEOUT_S * 1000)} ms",
    }


def t_watchdog(link, power):
    b0 = len(link.boots)
    t0 = time.monotonic()
    link.send("HANG")
    end = time.monotonic() + 8
    boot = None
    while time.monotonic() < end and boot is None:
        if len(link.boots) > b0:
            boot = link.boots[-1]
        time.sleep(0.01)
    if not boot:
        return {"passed": False, "notes": "no reboot seen"}
    back = link.wait_for(lambda f: f["state"] == "NOMINAL", 8.0)
    return {
        "passed": boot[1] in ("TASK_WDT", "INT_WDT", "WDT") and back is not None,
        "end_to_end_ms": round((boot[0] - t0) * 1000),
        "rejoin_s": round(back["pi_time"] - t0, 2) if back else None,
        "notes": f"reset reason {boot[1]}; NOMINAL again={back is not None}",
    }


TESTS = [
    ("normal", "Normal operation", t_normal),
    ("power_cut", "Primary sensor lost (power cut)", t_power_cut),
    ("invalid", "Invalid reading rejected", t_invalid),
    ("spike", "Spike caught by slew-rate check", t_spike),
    ("stuck", "Stuck-at sensor detected", t_stuck),
    ("drift", "Drift isolated by 2-of-3 voter", t_drift),
    ("chatter", "Recovery hysteresis (no chattering)", t_chatter),
    ("crc", "Corrupted frames rejected by CRC-16", t_crc),
    ("comms", "Communication timeout detected", t_comms),
    ("watchdog", "Firmware hang -> watchdog recovery", t_watchdog),
]


def run_tests(args):
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out = os.path.join(args.results, stamp)
    os.makedirs(out, exist_ok=True)
    link = Link(args.port, BAUD, os.path.join(out, "telemetry.csv"))
    power = OutputDevice(POWER_PIN, initial_value=True) if OutputDevice else None
    print("waiting for telemetry...")
    if not link.wait_for(lambda f: True, 5):
        sys.exit("no telemetry from the ESP32: check wiring, port and baud")
    results = []
    for key, title, fn in TESTS:
        if args.only and key not in args.only:
            continue
        if not ensure_nominal(link):
            print(f"[SKIP] {title}: system not NOMINAL before test")
            results.append({"key": key, "title": title, "passed": False, "notes": "not NOMINAL before test"})
            continue
        r = fn(link, power)
        r.pop("_expect_ms", None)
        r.update({"key": key, "title": title})
        results.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {title}: {r.get('notes', '')}")
    link.close()

    with open(os.path.join(out, "results.json"), "w") as f:
        json.dump({"run": stamp, "results": results}, f, indent=2)
    with open(os.path.join(out, "results.md"), "w") as f:
        f.write(f"# AERIS test run {stamp}\n\n")
        f.write("| Test | Result | Detection (device) | End-to-end | Recovery | Notes |\n|---|---|---|---|---|---|\n")
        for r in results:
            f.write(f"| {r['title']} | {'PASS' if r['passed'] else 'FAIL'} | "
                    f"{r.get('device_latency_ms', '')} ms | {r.get('end_to_end_ms', '')} ms | "
                    f"{r.get('rejoin_s', '')} s | {r.get('notes', '')} |\n")
    passed = sum(r["passed"] for r in results)
    print(f"\n{passed}/{len(results)} passed. Evidence saved to {out}/")


def run_log(args):
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    os.makedirs(args.results, exist_ok=True)
    path = os.path.join(args.results, f"log-{stamp}.csv")
    link = Link(args.port, BAUD, path)
    power = OutputDevice(POWER_PIN, initial_value=True) if OutputDevice else None  # keep sensor A powered
    print(f"logging to {path} (Ctrl-C to stop)")
    try:
        while True:
            time.sleep(1)
            fr = link.latest()
            if not fr:
                print("waiting for telemetry...")
                continue
            temps = " ".join("----" if t is None else f"{t:5.2f}" for t in fr["t"])
            out = "INVALID" if fr["out"] is None else f"{fr['out']:.2f}"
            print(f"{fr['state']:9} out={out:>7}  A/B/C={temps}  health={fr['health']} "
                  f"mask={fr['mask']:03b} failovers={fr['failovers']} lat={fr['latency_ms']}ms "
                  f"crc_err={link.crc_errors} link={'UP' if link.link_up else 'LOST'}")
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


def main():
    p = argparse.ArgumentParser(description="AERIS ground station")
    p.add_argument("--port", default=PORT)
    p.add_argument("--results", default="results")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("log")
    t = sub.add_parser("test")
    t.add_argument("--only", nargs="*", choices=[k for k, _, _ in TESTS])
    t.add_argument("--manual-power-cut", action="store_true",
                   help="laptop only: pull sensor A's VCC wire by hand instead of INJ A DEAD")
    pw = sub.add_parser("power")
    pw.add_argument("state", choices=["on", "off"])
    s = sub.add_parser("send")
    s.add_argument("text")
    args = p.parse_args()

    if args.cmd == "test":
        global MANUAL_POWER_CUT
        MANUAL_POWER_CUT = args.manual_power_cut
        run_tests(args)
    elif args.cmd == "log":
        run_log(args)
    elif args.cmd == "power":
        if OutputDevice is None:
            sys.exit("gpiozero not available")
        dev = OutputDevice(POWER_PIN, initial_value=args.state == "on")
        print(f"sensor A power {args.state}. Ctrl-C to release the pin.")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            dev.close()
    elif args.cmd == "send":
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.dtr, ser.rts = args.port, BAUD, False, False
        ser.open()
        ser.write(make_command(args.text))
        ser.close()


if __name__ == "__main__":
    main()
