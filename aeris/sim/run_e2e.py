#!/usr/bin/env python3
"""End-to-end test without hardware: runs the real fault manager inside a
host ESP32 simulator on a virtual serial port and drives it with the same
Pi test runner (aeris/pi/aeris.py) used on the bench.

    cd aeris/sim
    g++ -std=c++17 -O2 -I../firmware/aeris_esp32 esp32_sim.cpp \
        ../firmware/aeris_esp32/fault_manager.cpp -o esp32_sim
    python3 run_e2e.py
"""
import os
import pty
import subprocess
import sys
import tty

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "pi"))
import aeris  # noqa: E402

PWR = os.path.join(HERE, "power.flag")


class FakePower:
    """Stands in for gpiozero: the simulator reads this file as sensor A's power."""

    def __init__(self, pin, initial_value=True):
        self._w("1" if initial_value else "0")

    def _w(self, c):
        with open(PWR, "w") as f:
            f.write(c)

    def on(self):
        self._w("1")

    def off(self):
        self._w("0")

    def close(self):
        pass


def main():
    master, slave = pty.openpty()
    tty.setraw(master)
    tty.setraw(slave)
    FakePower(0)
    aeris.OutputDevice = FakePower
    sim = subprocess.Popen([os.path.join(HERE, "esp32_sim"), str(master), PWR], pass_fds=(master,))

    class Args:
        port = os.ttyname(slave)
        results = os.path.join(HERE, "sim-results")
        only = None

    try:
        aeris.run_tests(Args())
    finally:
        sim.kill()


if __name__ == "__main__":
    main()
