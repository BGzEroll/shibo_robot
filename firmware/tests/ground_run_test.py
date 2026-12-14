"""Run the ground recorder against a simulated board on a Linux pseudoterminal."""
import csv
import os
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import zlib
from pathlib import Path

RECORDER = Path(__file__).resolve().parents[1] / "tools" / "ground_run.py"


class GroundRunTest(unittest.TestCase):
    def run_trial(self, scenario):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "trial.csv"
            master, slave = pty.openpty()
            self.addCleanup(os.close, master)
            self.addCleanup(os.close, slave)
            limit = ["--hold"] if scenario in ("hold", "probe", "park") else ["--seconds", "0.15"]
            if scenario == "timing":
                limit.append("--timing")
            with subprocess.Popen(
                [sys.executable, str(RECORDER), "--port", os.ttyname(slave), "--wait-start",
                 *limit, "--output", str(output)],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            ) as process:
                try:
                    commands = self.emulate(process, master, scenario)
                    log = process.communicate(timeout=2)[0].decode()
                finally:
                    if process.poll() is None:
                        process.kill()
            rows = list(csv.DictReader(output.read_text().splitlines()))
            self.assertTrue(rows)
            self.assertEqual(rows[-1]["left_leg_permille"], "-31")
            self.assertEqual(rows[-1]["right_leg_c"], "37")
            self.assertEqual(rows[-1]["equilibrium_mrad"], "-120")
            self.assertEqual(rows[-1]["braking"], "1")
            if scenario == "roll":
                self.assertIn(4160, commands)
                self.assertIn("STOP confirmed", log)
                self.assertNotIn(256, commands)
                self.assertTrue(any(int(r["flags"]) & 1 for r in rows))
                self.assertEqual(int(rows[-1]["flags"]) & 1, 0)
                self.assertEqual(process.returncode, 0, log)
                return
            if scenario == "unready":
                self.assertIn("Start declined", log)
                self.assertEqual(set(commands), {0})
                self.assertEqual(process.returncode, 0, log)
                return
            self.assertIn(256, commands)
            self.assertEqual(commands[-1], 32)
            self.assertIn("BALANCE confirmed", log)
            self.assertIn("STOP confirmed", log)
            self.assertEqual(rows[-1]["mode"], "4")
            self.assertTrue(any(int(r["flags"]) & 1 for r in rows))
            if scenario in ("lost", "drift"):
                self.assertNotEqual(process.returncode, 0)
                self.assertIn("lost telemetry" if scenario == "lost" else "trial drifted", log)
            else:
                self.assertEqual(process.returncode, 0, log)
            if scenario == "timing":
                self.assertIn("pwm_updates=100", log)
                self.assertIn("PWM cycles late=1 margin=-40", log)
            if scenario == "park":
                self.assertIn("Parked at -28.6 deg", log)
                self.assertIn(512, commands)
            if scenario == "hold":
                active = [int(r["time_us"]) for r in rows if r["mode"] == "1"]
                self.assertGreater(active[-1] - active[0], 5_000_000)

    def emulate(self, process, master, scenario):
        commands = []
        rx = bytearray()
        start = time.monotonic()
        asked = cancelled = stopped = False
        moving = release = None
        armed_at = parked_at = None
        tick = 0
        while process.poll() is None and time.monotonic() - start < 5:
            if select.select([master], [], [], 0.01)[0]:
                rx.extend(os.read(master, 1024))
            while len(rx) >= 17:
                self.assertEqual(rx[:2], b"SR")
                self.assertEqual(sum(rx[2:16]) & 255, rx[16])
                buttons = int.from_bytes(rx[2:4], "little")
                axes = struct.unpack("<6h", rx[4:16])
                if scenario == "probe" and any(axes):
                    self.assertIsNotNone(armed_at)
                    self.assertEqual(axes, (0, 169, 0, 0, 0, 0))
                    if moving is None:
                        moving = time.monotonic()
                else:
                    self.assertEqual(axes, (0,) * 6)
                    if moving is not None and release is None:
                        release = time.monotonic()
                        process.stdin.write(b"stop\n")
                        process.stdin.flush()
                del rx[:17]
                commands.append(buttons)
                if buttons == 256 and armed_at is None:
                    armed_at = tick
                if buttons == 512 and parked_at is None:
                    parked_at = tick
                if buttons == 32:
                    stopped = True
            if not commands:
                continue
            tick += 1
            if not asked and tick == 12:
                process.stdin.write(b"roll\n" if scenario == "roll" else b"start\n")
                process.stdin.flush()
                asked = True
            if ((scenario == "unready" and tick == 35) or (scenario == "hold" and tick == 80)) and not cancelled:
                process.stdin.write(b"stop\n")
                process.stdin.flush()
                cancelled = True
            mode, state, flags = (4, 2, 8) if scenario == "unready" and tick < 20 else (4, 8, 30)
            if armed_at is not None and not stopped:
                if tick < armed_at + 5:
                    mode, state, flags = 0, 4, 14
                else:
                    mode, state, flags = 1, 5, 15
                if scenario == "lost" and tick > armed_at + 8:
                    continue
            if scenario in ("probe", "park") and armed_at is not None and tick == armed_at + 10:
                process.stdin.write((scenario + "\n").encode())
                process.stdin.flush()
            period_us = 100000 if scenario == "hold" else 10000
            fields = [0] * 16
            if scenario == "roll":
                fields[0] = -500000
                if commands[-1] == 4160:
                    state, flags = 5, 15
                if stopped and not cancelled:
                    process.stdin.write(b"stop\n")
                    process.stdin.flush()
                    cancelled = True
            if parked_at is not None:
                if tick < parked_at + 4:
                    mode, state, flags = 2, 5, 15
                else:
                    mode, state, flags = 4, 8, 30
                    fields[0] = -500000
            if scenario == "drift" and armed_at is not None and tick > armed_at + 8:
                fields[8] = fields[9] = -4200
            packet = struct.pack("<2sQi7h2i2hHB2I4B2h2B7hB", b"SW", tick * period_us, *fields,
                                 state, mode, 0, flags, -31, 42, 36, 37, 80, 69, -35, 40, -120, -4, 310, 1)
            frame = packet + struct.pack("<I", zlib.crc32(packet))
            if tick == 2:
                os.write(master, b"boot log\n" + frame[:-1] + bytes([frame[-1] ^ 1]))
            os.write(master, frame)
            if scenario == "timing" and stopped:
                os.write(master, b"\nVIN=8.32 V pwm_upd\nVIN=8.32 V pwm_updates=100 late=2 margin=-1 us "
                                 b"pwm_gap=102 us right_gap=300 us ctrl_max=1050 us\r\n"
                                 b"PWM cycles late=1 margin=-40 max=5040 stale=0 pi=20 retries=5\r\n")
        if scenario == "probe":
            self.assertIsNotNone(release)
            self.assertTrue(0.75 < release - moving < 1.0)
        return commands

    def test_read_timing_before_close(self):
        self.run_trial("timing")

    def test_roll_returns_to_disabled(self):
        self.run_trial("roll")

    def test_balance_then_stop(self):
        self.run_trial("balanced")

    def test_encoder_drift_stops_zero_speed_trial(self):
        self.run_trial("drift")

    def test_probe_pulse_returns_to_neutral(self):
        self.run_trial("probe")

    def test_park_on_rear_support(self):
        self.run_trial("park")

    def test_hold_until_stop(self):
        self.run_trial("hold")

    def test_lost_telemetry_stops_board(self):
        self.run_trial("lost")

    def test_declined_start_does_not_arm_later(self):
        self.run_trial("unready")


if __name__ == "__main__":
    unittest.main()
