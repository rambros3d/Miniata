#!/usr/bin/env python3
"""
pty-based fake firmware for the Miniata actuator.

Emulates `miniata_uart` closely enough to exercise the characterization runner
without a board: the same 20 Hz key:value telemetry, the same `ok:`/`err:`
acknowledgements, and a simple kinematic plant with a hard speed limit, a
stiction threshold and a constant superloop rate.

Two ways to run it:

    # Self-test: serve on a pty, run the real runner against it, assert the
    # contract (ceiling gating, sample counts, saturation, disarm, report).
    python3 fake_miniata_pty.py --self-test

    # Serve for interactive/manual use (prints the pty path to connect to).
    python3 fake_miniata_pty.py --serve

The self-test exits non-zero on the first failed assertion.
"""

import argparse
import json
import math
import os
import pty
import select
import subprocess
import sys
import tempfile
import threading
import time
import tty

TELEMETRY_PERIOD_S = 0.05   # 20 Hz, matches firmware
LOOP_HZ_DEFAULT = 6000.0    # plausible superloop rate for the assertion runs
SPEED_LIMIT_DEFAULT = 12.0  # rad/s output at which this fake saturates
STICTION_V = 0.60           # torque below this produces no motion

GEAR_RATIO = 21.1538461
KV_RAD_PER_V = 450.0


def _frange(start, stop, step):
    values, value = [], start
    step = abs(step) or 1.0
    while value <= stop + 1e-9:
        values.append(round(value, 4))
        value += step
    return values


class FakeMiniata:
    """Minimal plant: velocity/torque/position modes with a speed ceiling."""

    def __init__(self, speed_limit, loop_hz, invert=False):
        self.speed_limit = speed_limit
        self.loop_hz = loop_hz
        # invert=True emulates the historical kinematic-sign bug: the plant
        # turns the wrong way for the commanded direction.
        self.output_sign = -1.0 if invert else 1.0
        self.pos = 0.0        # unwrapped output position (rad)
        self.vel = 0.0        # output velocity (rad/s)
        self.arm = 0
        self.mode = "idle"
        self.ceiling_v = 1.5
        self.target = 0.0     # position target
        self.target_vel = 0.0
        self.effort = 0.0
        self.vmax = 10.0
        self.commands = []

    # -- dynamics -----------------------------------------------------------
    def achievable_speed(self):
        by_voltage = max(0.0, (self.ceiling_v - 1.0)) * KV_RAD_PER_V / GEAR_RATIO
        return min(self.speed_limit, by_voltage)

    def _approach(self, target_vel, dt, tau):
        self.vel += (target_vel - self.vel) * min(1.0, dt / tau)

    def step(self, dt):
        if not self.arm:
            self.vel *= max(0.0, 1.0 - dt / 0.05)
            self.pos += self.vel * dt
            return

        cap = self.achievable_speed()
        if self.mode == "velocity":
            target = max(-cap, min(cap, self.target_vel))
            self._approach(target, dt, 0.08)
        elif self.mode == "torque":
            if abs(self.effort) <= STICTION_V:
                self._approach(0.0, dt, 0.05)  # stiction: no breakaway
            else:
                target = math.copysign(min(cap, (abs(self.effort) - STICTION_V) * 30.0),
                                       self.effort)
                self._approach(target, dt, 0.10)
        elif self.mode in ("direct", "trap"):
            v_cmd = max(-self.vmax, min(self.vmax, 2.5 * (self.target - self.pos)))
            self._approach(v_cmd, dt, 0.05)
        else:
            self._approach(0.0, dt, 0.05)
        self.pos += self.vel * dt

    # -- protocol -----------------------------------------------------------
    def telemetry(self):
        # iq is the firmware's Vq*2 (1 / 0.5 ohm), mvel the rotor velocity.
        vq = self.effort if self.mode == "torque" else self.vel / KV_RAD_PER_V
        return (
            f"pos:{self.output_sign * self.pos:.3f} "
            f"vel:{self.output_sign * self.vel:.3f} iq:{2.0 * vq:.3f} "
            f"mot:{self.pos * -GEAR_RATIO:.3f} mvel:{-GEAR_RATIO * self.vel:.2f} "
            f"arm:{self.arm} lhz:{int(self.loop_hz)}"
        )

    def handle(self, cmd):
        self.commands.append(cmd)
        if cmd == "arm":
            self.arm = 1
            return "ok: armed"
        if cmd == "disarm":
            self.arm = 0
            self.mode = "idle"
            self.vel = 0.0
            return "ok: disarmed"
        if cmd == "zero":
            self.pos = 0.0
            return "ok: zeroed"
        if cmd.startswith("lim_volt"):
            self.ceiling_v = float(cmd.split()[1])
            return f"ok: lim_volt={self.ceiling_v:.3f}"
        if cmd.startswith("lim_curr"):
            return "err: unknown command 'lim_curr'"
        if cmd.startswith("v "):
            self.mode = "velocity"
            self.target_vel = float(cmd.split()[1])
            return f"ok: v vel={self.target_vel:.3f}"
        if cmd.startswith("t "):
            self.mode = "torque"
            self.effort = float(cmd.split()[1])
            return f"ok: t effort={self.effort:.3f}"
        if cmd.startswith("p "):
            self.mode = "direct"
            self.target = float(cmd.split()[1])
            self.vmax = 8.0
            return f"ok: p direct_pos={self.target:.3f}"
        if cmd.startswith("q "):
            parts = cmd.split()
            self.mode = "trap"
            self.target = float(parts[1])
            if len(parts) > 2:
                self.vmax = float(parts[2])
            return f"ok: q pos={self.target:.3f} vmax={self.vmax:.2f}"
        if cmd.startswith("telem"):
            return "ok: telemetry=1"
        if cmd.startswith("plotter"):
            return "ok: plotter=0"
        if cmd in ("save", "s"):
            return "ok: config save requested"
        return f"err: unknown command '{cmd}'"


def serve(master_fd, stop_event, device, log_path):
    """Pump commands from the pty master until told to stop."""
    buf = b""
    last = time.time()
    next_telem = time.time()
    while not stop_event.is_set():
        now = time.time()
        dt = now - last
        last = now
        try:
            ready, _, _ = select.select([master_fd], [], [], 0.005)
        except (OSError, ValueError):
            break
        if ready:
            try:
                chunk = os.read(master_fd, 512)
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                cmd = line.decode("utf-8", errors="replace").strip()
                if not cmd:
                    continue
                response = device.handle(cmd)
                try:
                    os.write(master_fd, (response + "\n").encode())
                except OSError:
                    break
        device.step(min(dt, 0.05))
        if time.time() >= next_telem:
            next_telem += TELEMETRY_PERIOD_S
            try:
                os.write(master_fd, (device.telemetry() + "\n").encode())
            except OSError:
                break

    if log_path:
        with open(log_path, "w") as fh:
            json.dump(device.commands, fh, indent=2)


def _run_against_fake(args, extra, loop_hz=None, speed_limit=None, invert=None):
    """Start the fake on a pty, run the real runner, return (proc, device, log)."""
    master_fd, slave_fd = pty.openpty()
    # Raw mode on the slave: without it the line discipline echoes everything
    # written to the master back into it, and the fake answers its own replies.
    tty.setraw(slave_fd)
    slave_name = os.ttyname(slave_fd)
    device = FakeMiniata(
        speed_limit if speed_limit is not None else args.speed_limit,
        loop_hz if loop_hz is not None else args.loop_hz,
        invert=bool(invert),
    )
    stop_event = threading.Event()
    log_path = args.log
    thread = threading.Thread(
        target=serve, args=(master_fd, stop_event, device, log_path), daemon=True
    )
    thread.start()

    runner = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "characterize_closed_loop.py")
    cmd = [sys.executable, runner, "--port", slave_name] + extra
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    finally:
        stop_event.set()
        thread.join(timeout=2.0)
        for fd in (master_fd, slave_fd):
            try:
                os.close(fd)
            except OSError:
                pass
    return proc, device


def _assert(condition, message, proc=None):
    if condition:
        return
    if proc is not None:
        sys.stderr.write("\n--- runner stdout ---\n" + proc.stdout)
        sys.stderr.write("\n--- runner stderr ---\n" + proc.stderr)
    sys.stderr.write(f"\nSELF-TEST FAILED: {message}\n")
    sys.exit(1)


def self_test(args):
    report_path = args.report or os.path.join(
        tempfile.gettempdir(), "miniata_selftest_report.json"
    )
    if os.path.exists(report_path):
        os.remove(report_path)

    print("Run 1: all stages against the fake (speed limit 12 rad/s, loop 6 kHz)")
    proc, device = _run_against_fake(args, [
        "--dwell", "1.0",
        "--torque-min-v", "0.5", "--torque-max-v", "1.5", "--torque-step-v", "0.5",
        "--vel-start", "5", "--vel-max", "20", "--vel-step", "5",
        "--position-dwell", "1.2",
        "--report", report_path,
    ])
    _assert(proc.returncode == 0, f"runner exited {proc.returncode}", proc)
    _assert(os.path.exists(report_path), "no JSON report written", proc)

    with open(report_path) as fh:
        report = json.load(fh)

    torque = report["torque"]
    _assert(len(torque) == 3, f"expected 3 torque steps, got {len(torque)}", proc)
    _assert(torque[0]["stalled"], "0.5 V step should be flagged as stall", proc)
    _assert(not torque[-1]["stalled"], "1.5 V step should produce motion", proc)

    for entry in torque + report["velocity"] + report["position"]:
        _assert(entry["samples"] >= 15,
                f"dwell produced only {entry['samples']} samples (need >=15)", proc)

    ceiling = report["ceiling"]
    _assert(ceiling is not None, "no ceiling recorded", proc)
    _assert(9.0 <= ceiling["out_vel"] <= 12.5,
            f"ceiling {ceiling['out_vel']:.2f} rad/s outside the fake's limit", proc)
    _assert("torque/load" in ceiling["mechanism"],
            f"mechanism misclassified: {ceiling['mechanism']}", proc)
    _assert(not ceiling["stretch_target_100_rad_s_reached"],
            "100 rad/s should not be reported as reached", proc)

    # Every `v` command must be immediately preceded by its own ceiling command.
    commands = device.commands
    checked = 0
    for i, cmd in enumerate(commands):
        if cmd.startswith("v ") and not cmd.startswith("v 0"):
            target = float(cmd.split()[1])
            expected = min(5.0, 1.0 + GEAR_RATIO * abs(target) / KV_RAD_PER_V)
            prev = commands[i - 1]
            _assert(prev.startswith("lim_volt"),
                    f"{cmd!r} was not preceded by lim_volt (saw {prev!r})", proc)
            got = float(prev.split()[1])
            _assert(abs(got - round(expected, 2)) < 0.006,
                    f"ceiling for {target} rad/s was {got} V, expected {expected:.2f} V", proc)
            checked += 1
    _assert(checked >= 3, f"only {checked} gated velocity steps observed", proc)

    # Shutdown ordering and final state.
    _assert("disarm" in commands, "disarm was never issued", proc)
    _assert(commands[-1] == "disarm", f"last command was {commands[-1]!r}, not disarm", proc)
    _assert(device.arm == 0, "fake still reports armed after the run", proc)
    _assert("Motor disarmed (arm:0 confirmed)" in proc.stdout,
            "runner did not confirm arm:0", proc)

    print("  ok: stall flagged, samples >=15/step, ceiling gated, arm:0 confirmed")

    print("\nRun 2: velocity only, loop 1.5 kHz (must be classified as commutation)")
    proc2, _ = _run_against_fake(
        args,
        ["--stages", "velocity", "--dwell", "1.0", "--no-report",
         "--vel-start", "15", "--vel-max", "20", "--vel-step", "5"],
        loop_hz=1500.0,
    )
    _assert(proc2.returncode == 0, f"runner exited {proc2.returncode}", proc2)
    _assert("commutation sampling" in proc2.stdout,
            "commutation-limited ceiling not classified as such", proc2)
    print("  ok: low loop rate classified as commutation-limited")

    print("\nRun 3: inverted plant (kinematic sign bug) must abort the ramp")
    proc3, _ = _run_against_fake(
        args,
        ["--stages", "velocity", "--dwell", "1.0", "--no-report",
         "--vel-start", "5", "--vel-max", "10", "--vel-step", "5"],
        invert=True,
    )
    _assert(proc3.returncode != 0, "inverted plant did not fail the run", proc3)
    _assert("kinematic sign is inverted" in proc3.stderr,
            "inversion was not reported as a kinematic sign error", proc3)
    _assert("Motor disarmed (arm:0 confirmed)" in proc3.stdout,
            "inverted run did not disarm", proc3)
    print("  ok: inversion aborts with a sign error and still disarms")

    print("\nSELF-TEST PASSED")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--self-test", action="store_true",
                        help="run the characterization runner against this fake")
    parser.add_argument("--serve", action="store_true",
                        help="just serve on a pty and print the slave path")
    parser.add_argument("--speed-limit", type=float, default=SPEED_LIMIT_DEFAULT,
                        help="fake output speed ceiling (rad/s)")
    parser.add_argument("--loop-hz", type=float, default=LOOP_HZ_DEFAULT,
                        help="fake superloop rate reported in telemetry")
    parser.add_argument("--log", default=None,
                        help="write the received command sequence to this JSON path")
    parser.add_argument("--report", default=None,
                        help="JSON report path for the self-test run")
    args = parser.parse_args()

    if not (args.self_test or args.serve):
        parser.error("choose --self-test or --serve")

    if args.self_test:
        return self_test(args)

    # Serve mode: hold the pty open until interrupted.
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    print(os.ttyname(slave_fd), flush=True)
    device = FakeMiniata(args.speed_limit, args.loop_hz)
    try:
        serve(master_fd, threading.Event(), device, args.log)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())

