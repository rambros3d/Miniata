#!/usr/bin/env python3
"""
Miniata Actuator Closed-Loop Ceiling Characterization

Runs three stages against the `miniata_uart` firmware over USART1 (PB6/PB7):

  Stage 1  Torque     t 0.5 ... 4.0 V   go/no-go gate: does the motor spin at all
  Stage 2  Velocity   v 5 ... ceiling   finds the empirical output-velocity ceiling
  Stage 3  Position   p / q moves       direct and trapezoidal settling

Safety model
------------
The voltage ceiling is raised in proportion to the commanded output velocity
before each velocity setpoint:

    V_ceil = min(5.0, 1.0 + GEAR_RATIO * |v_out| / KV_RAD_PER_V)

At standstill only 1.0 V of headroom exists (the 1104 winding is ~0.55 ohm, so
1.0 V is already ~1.8 A); everything above that is granted only as back-EMF
opposes it. The firmware additionally clamps Uq to this ceiling, so the ramp
cannot command a stall current that trips the DRV8311's ~3.2 A OCP comparator.

The motor is disarmed on every exit path, including exceptions and Ctrl-C, and
the disarm is confirmed from telemetry before the port is closed.

Direction is asserted at every stage: output velocity must share the sign of the
commanded torque or velocity. A reversed kinematic sign - the bug this project
already hit once - would otherwise read as perfect tracking, because the ceiling
and saturation tests consume |velocity|.

Telemetry contract (firmware -> host, 20 Hz, key:value):

    pos:<rad> vel:<rad/s> iq:<Vq*2> mot:<rad> mvel:<rad/s> arm:<0|1> lhz:<Hz>

`iq` is the firmware's Vq scaled by 2.0 (= 1 / 0.5 ohm), so Vq = iq / 2.
`mvel` is the motor-encoder rotor velocity, unfiltered. `lhz` is the superloop
rate in Hz, i.e. how often FOC receives a sensor sample.

Usage
-----
    python3 characterize_closed_loop.py                       # all stages
    python3 characterize_closed_loop.py --stages velocity
    python3 characterize_closed_loop.py --report run1.json
    python3 characterize_closed_loop.py --no-report            # do not write JSON

By default a JSON summary is written to characterize_<UTC timestamp>.json, so
the measured ceiling is never left only in scrollback.

Exit status is non-zero if any stage failed or the final disarm was not
confirmed.
"""

import argparse
import json
import math
import sys
import time

try:
    import serial
except ImportError:  # pragma: no cover - environment guard
    sys.exit("pyserial is required: pip install pyserial")


# --------------------------------------------------------------------------
# Physics constants (see handover.md and AGENTS.md)
# --------------------------------------------------------------------------
GEAR_RATIO = 21.1538461      # 3-stage planetary, output:input
POLE_PAIRS = 7               # 12N14P, measured 2*pi / 0.8904 = 7.06
KV_RAD_PER_V = 450.0         # 4300 RPM/V no-load -> rad/s per volt
WINDING_OHM = 0.55           # 1104 phase resistance, 0.50-0.60 ohm
MAX_RAIL_V = 5.0             # external 5 V battery
STATIONARY_HEADROOM_V = 1.0  # standstill allowance before back-EMF helps

REQUIRED_FIELDS = ("pos", "vel", "iq", "mot", "mvel", "arm", "lhz")


class ProtocolError(RuntimeError):
    """Firmware rejected a command or the link produced unusable output."""


def parse_telemetry(line):
    """Return a telemetry record dict, or None if the line is not telemetry."""
    if not line.startswith("pos:"):
        return None
    record = {}
    for token in line.split():
        if ":" not in token:
            continue
        key, _, value = token.partition(":")
        try:
            record[key] = float(value)
        except ValueError:
            return None
    missing = [f for f in REQUIRED_FIELDS if f not in record]
    if missing:
        raise ProtocolError(
            f"telemetry line missing field(s) {', '.join(missing)}: {line!r} "
            f"(firmware telemetry format changed?)"
        )
    return record


def mean_of(records, key):
    return sum(r[key] for r in records) / len(records) if records else 0.0


def steady_window(records, fraction=0.3):
    """Last `fraction` of a dwell, i.e. after transients have decayed."""
    if not records:
        return []
    count = max(1, int(round(len(records) * fraction)))
    return records[-count:]


def voltage_ceiling(v_out, rail=MAX_RAIL_V):
    """Voltage ceiling that keeps stall current inside the OCP envelope."""
    return min(rail, STATIONARY_HEADROOM_V + GEAR_RATIO * abs(v_out) / KV_RAD_PER_V)


def rotor_speed(out_vel):
    return abs(out_vel) * GEAR_RATIO


def electrical_hz(out_vel):
    return rotor_speed(out_vel) / (2.0 * math.pi) * POLE_PAIRS


# --------------------------------------------------------------------------
# Serial client
# --------------------------------------------------------------------------
class MiniataClient:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.2)
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def _read_line(self):
        return self.ser.readline().decode("utf-8", errors="replace").strip()

    def command(self, text, timeout_s=1.0):
        """Send a command and wait for its `ok:` reply. Raises on `err:`."""
        self.ser.write((text + "\n").encode())
        self.ser.flush()
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            line = self._read_line()
            if not line:
                continue
            if line.startswith("err:"):
                raise ProtocolError(f"command {text!r} rejected: {line}")
            if line.startswith("ok:"):
                return line
            # Anything else is unsolicited telemetry or a banner line.
        raise ProtocolError(f"command {text!r} produced no acknowledgement")

    def collect(self, duration_s):
        """Collect telemetry for `duration_s`; raises if none arrived."""
        deadline = time.time() + duration_s
        records = []
        while time.time() < deadline:
            line = self._read_line()
            if not line:
                continue
            if line.startswith("err:"):
                raise ProtocolError(line)
            record = parse_telemetry(line)
            if record is not None:
                records.append(record)
        if not records:
            raise ProtocolError(
                f"no telemetry during {duration_s:.1f}s window "
                f"(telemetry disabled, wrong port, or firmware hung)"
            )
        return records

    def wait_arm_state(self, want, timeout_s=2.0):
        """Wait for a telemetry record reporting the requested arm state."""
        deadline = time.time() + timeout_s
        seen = None
        while time.time() < deadline:
            line = self._read_line()
            if not line:
                continue
            record = parse_telemetry(line)
            if record is None:
                continue
            seen = int(record["arm"])
            if seen == want:
                return True, seen
        return False, seen

    def disarm(self):
        """Best-effort safe shutdown; returns (confirmed, observed_arm_state)."""
        for cmd in ("v 0.0", "t 0.0", "disarm"):
            try:
                self.command(cmd, timeout_s=0.5)
            except Exception:
                # Keep trying the remaining shutdown commands regardless.
                pass
        confirmed, seen = self.wait_arm_state(0, timeout_s=2.0)
        return confirmed, seen


# --------------------------------------------------------------------------
# Characterization stages
# --------------------------------------------------------------------------
class Runner:
    def __init__(self, client, args):
        self.client = client
        self.args = args
        self.results = {
            "torque": [],
            "velocity": [],
            "position": [],
            "ceiling": None,
            "power_rail_v": args.rail,
        }

    # -- Stage 1 ------------------------------------------------------------
    def stage_torque(self):
        print("\n" + "=" * 74)
        print("STAGE 1  Torque sweep (go/no-go gate)")
        print("=" * 74)
        print("  NOTE: the top steps sit at the DRV8311 OCP rail by design.")
        print("        Touch the motor bell after this stage before continuing.\n")

        self.client.command(f"lim_volt {self.args.torque_ceiling_v:.2f}")
        self.client.command("arm")

        steps = self._frange(
            self.args.torque_min_v, self.args.torque_max_v, self.args.torque_step_v
        )
        for v in steps:
            self.client.command(f"t {v:.2f}")
            samples = self.client.collect(self.args.torque_dwell)
            self.client.command("t 0.00")
            time.sleep(0.2)

            tail = steady_window(samples)
            out_vel = mean_of(tail, "vel")
            mvel = mean_of(tail, "mvel")
            vq = mean_of(tail, "iq") / 2.0
            travel = samples[-1]["pos"] - samples[0]["pos"]

            # BEMF-corrected current: what actually flows, not what was asked for.
            bemf = abs(mvel) / KV_RAD_PER_V
            current = max(0.0, abs(vq) - bemf) / self.args.winding_ohm
            stalled = abs(out_vel) < 0.2 and abs(travel) < 0.01

            # A calibrated actuator turns the way the torque pushes it. If the
            # sign disagrees, the kinematic mapping is inverted and every later
            # number in this run is untrustworthy.
            if not stalled and (v > 0) != (out_vel > 0):
                raise ProtocolError(
                    f"t {v:+.2f} V produced {out_vel:+.2f} rad/s output: motion "
                    f"opposes the commanded torque direction. The output-to-rotor "
                    f"kinematic sign is inverted (check sensor_direction and "
                    f"MINIATA_GEAR_RATIO in motor_app.cpp); no ceiling is meaningful "
                    f"until that is fixed."
                )

            entry = {
                "effort_v": v,
                "vq_v": vq,
                "out_vel": out_vel,
                "rotor_vel": mvel,
                "travel_rad": travel,
                "current_est_a": current,
                "stalled": stalled,
                "loop_hz": mean_of(tail, "lhz"),
                "samples": len(samples),
            }
            self.results["torque"].append(entry)

            flag = "  <-- STALL/CHOPPED" if stalled else ""
            print(
                f"  t {v:4.2f} V | Vq {vq:5.2f} V | out {out_vel:7.2f} rad/s | "
                f"rotor {mvel:8.1f} rad/s | travel {travel:+7.2f} rad | "
                f"I~{current:4.2f} A{flag}"
            )

        spun = [e for e in self.results["torque"] if not e["stalled"]]
        if not spun:
            raise ProtocolError(
                "no torque step produced motion - motor not spinning. "
                "Do not attribute a velocity ceiling to commutation limits."
            )
        print(f"\n  Spun at {len(spun)}/{len(steps)} steps (motor is alive).")

    # -- Stage 2 ------------------------------------------------------------
    def stage_velocity(self):
        print("\n" + "=" * 74)
        print("STAGE 2  Velocity ramp and ceiling discovery")
        print("=" * 74)

        self.client.command("arm")
        steps = self._frange(
            self.args.vel_start, self.args.vel_max, self.args.vel_step
        )
        previous = None
        stop_reason = "reached --vel-max"

        for target in steps:
            ceiling = voltage_ceiling(target, self.args.rail)
            self.client.command(f"lim_volt {ceiling:.2f}")
            self.client.command(f"v {target:.2f}")

            samples = self.client.collect(self.args.dwell)
            tail = steady_window(samples)
            out_vel = mean_of(tail, "vel")
            mvel = mean_of(tail, "mvel")
            loop_hz = mean_of(tail, "lhz")
            f_elec = electrical_hz(out_vel)
            samples_per_cycle = loop_hz / f_elec if f_elec > 1.0 else float("nan")

            # Same direction assertion as the torque stage: a reversed kinematic
            # sign would otherwise read as 100% tracking, because |vel| is what
            # the ceiling and saturation tests consume.
            if abs(out_vel) > 0.5 and (target > 0) != (out_vel > 0):
                raise ProtocolError(
                    f"v {target:+.2f} produced {out_vel:+.2f} rad/s output: the "
                    f"output-to-rotor kinematic sign is inverted. Fix "
                    f"target_mot_vel in motor_app.cpp before measuring a ceiling."
                )

            entry = {
                "target": target,
                "ceiling_v": ceiling,
                "out_vel": out_vel,
                "rotor_vel": mvel,
                "elec_hz": f_elec,
                "loop_hz": loop_hz,
                "samples_per_elec_cycle": samples_per_cycle,
                # Signed: a backwards run must not read as 100% tracking.
                "tracking_pct": 100.0 * out_vel / target if target else 0.0,
                "samples": len(samples),
            }
            self.results["velocity"].append(entry)

            print(
                f"  v {target:6.2f} | ceil {ceiling:4.2f} V | out {out_vel:7.2f} rad/s "
                f"({abs(out_vel) * 9.5493:6.0f} rpm) | rotor {abs(mvel):7.1f} rad/s | "
                f"f_e {f_elec:6.0f} Hz | loop {loop_hz:6.0f} Hz | "
                f"samp/cycle {samples_per_cycle:5.1f} | track {entry['tracking_pct']:5.1f}%"
            )

            if previous is not None:
                gain = abs(out_vel) - abs(previous["out_vel"])
                if gain < 0.25 * self.args.vel_step:
                    stop_reason = (
                        f"saturated: gain {gain:+.2f} rad/s for "
                        f"+{self.args.vel_step:.2f} rad/s commanded"
                    )
                    break
            previous = entry

        self.client.command("v 0.00")
        time.sleep(0.3)

        self._summarize_ceiling(stop_reason)

    def _summarize_ceiling(self, stop_reason):
        records = self.results["velocity"]
        peak = max(records, key=lambda r: abs(r["out_vel"]))
        peak_abs = abs(peak["out_vel"])

        # Which wall did we hit? Back-EMF needs Vq > BEMF; commutation needs
        # enough loop passes per electrical cycle.
        rail_limited = peak["ceiling_v"] >= self.args.rail - 0.01
        samples_per_cycle = peak["samples_per_elec_cycle"]
        commutation_limited = samples_per_cycle < 10.0

        if commutation_limited:
            mechanism = (
                f"commutation sampling ({samples_per_cycle:.1f} loop passes per "
                f"electrical cycle at {peak['elec_hz']:.0f} Hz)"
            )
        elif rail_limited:
            mechanism = "supply rail (voltage ceiling reached 5.0 V)"
        else:
            mechanism = "torque/load (velocity stopped rising with voltage headroom left)"

        # VBUS is not measured on this board (present_vbus is a constant 5.0 V),
        # so supply sag cannot be separated from load torque. Say so instead of
        # implying the motor was characterized out of headroom when the battery
        # may simply have been dipping.
        caveats = []
        if not rail_limited and not commutation_limited:
            caveats.append(
                "supply sag cannot be excluded: VBUS is not measured on this board"
            )

        ceiling = {
            "out_vel": peak_abs,
            "out_rpm": peak_abs * 9.5493,
            "rotor_vel": abs(peak["rotor_vel"]),
            "rotor_rpm": abs(peak["rotor_vel"]) * 9.5493,
            "elec_hz": peak["elec_hz"],
            "loop_hz": peak["loop_hz"],
            "samples_per_elec_cycle": samples_per_cycle,
            "ceiling_v": peak["ceiling_v"],
            "stop_reason": stop_reason,
            "mechanism": mechanism,
            "caveats": caveats,
            "stretch_target_100_rad_s_reached": peak_abs >= 100.0,
        }
        self.results["ceiling"] = ceiling

        print("\n" + "-" * 74)
        print("EMPIRICAL VELOCITY CEILING")
        print(f"  Output shaft : {ceiling['out_vel']:7.2f} rad/s ({ceiling['out_rpm']:6.0f} rpm)")
        print(f"  Motor rotor  : {ceiling['rotor_vel']:7.1f} rad/s ({ceiling['rotor_rpm']:6.0f} rpm)")
        print(f"  Electrical   : {ceiling['elec_hz']:7.0f} Hz ({POLE_PAIRS} pole pairs)")
        print(f"  Loop rate    : {ceiling['loop_hz']:7.0f} Hz "
              f"({samples_per_cycle:5.1f} passes per electrical cycle)")
        print(f"  Stop reason  : {stop_reason}")
        print(f"  Limiting     : {mechanism}")
        for caveat in caveats:
            print(f"  Caveat       : {caveat}")
        print(f"  100 rad/s stretch target: "
              f"{'REACHED' if ceiling['stretch_target_100_rad_s_reached'] else 'not reached'}")
        print("-" * 74)

    # -- Stage 3 ------------------------------------------------------------
    def stage_position(self):
        print("\n" + "=" * 74)
        print("STAGE 3  Position verification (direct and trapezoidal)")
        print("=" * 74)

        self.client.command("arm")
        self.client.command(f"lim_volt {self.args.position_ceiling_v:.2f}")

        # Re-zero, then hold the reference with a zero-magnitude step so the
        # reference change itself never commands motion.
        self.client.command("zero")
        self.client.command("p 0.000")
        time.sleep(0.3)

        print("\n  Direct position (p <rad>)")
        for target in self.args.direct_targets:
            self.client.command(f"p {target:.3f}")
            samples = self.client.collect(self.args.position_dwell)
            tail = steady_window(samples)
            settled = mean_of(tail, "pos")
            error = target - settled
            entry = {
                "mode": "direct",
                "target": target,
                "settled": settled,
                "error_rad": error,
                "error_deg": math.degrees(error),
                "peak_vel": max(abs(r["vel"]) for r in samples),
                "samples": len(samples),
            }
            self.results["position"].append(entry)
            print(
                f"    p {target:+7.3f} -> {settled:+7.3f} rad | "
                f"err {error:+7.3f} rad ({entry['error_deg']:+6.1f} deg)"
            )

        print("\n  Trapezoidal profile (q <rad> <vmax> <amax>)")
        for target, vmax, amax in self.args.trap_moves:
            self.client.command(f"q {target:.3f} {vmax:.2f} {amax:.2f}")
            samples = self.client.collect(self.args.position_dwell)
            tail = steady_window(samples)
            settled = mean_of(tail, "pos")
            error = target - settled
            peak = max(abs(r["vel"]) for r in samples)
            entry = {
                "mode": "trapezoid",
                "target": target,
                "vmax": vmax,
                "amax": amax,
                "settled": settled,
                "error_rad": error,
                "error_deg": math.degrees(error),
                "peak_vel": peak,
                "peak_vs_vmax_pct": 100.0 * peak / vmax if vmax else 0.0,
                "samples": len(samples),
            }
            self.results["position"].append(entry)
            print(
                f"    q {target:+7.3f} @ vmax {vmax:5.1f} -> {settled:+7.3f} rad | "
                f"err {error:+7.3f} rad ({entry['error_deg']:+6.1f} deg) | "
                f"peak {peak:5.2f} rad/s ({entry['peak_vs_vmax_pct']:4.0f}% of vmax)"
            )

    # -- helpers ------------------------------------------------------------
    @staticmethod
    def _frange(start, stop, step):
        values = []
        value = start
        # Guard against float drift and infinite loops on a zero step.
        step = abs(step) or 1.0
        while value <= stop + 1e-9:
            values.append(round(value, 4))
            value += step
        return values

    # -- orchestration ------------------------------------------------------
    def run(self, stages):
        self.client.command("telem 1")
        self.client.command("plotter 0")
        if "torque" in stages:
            self.stage_torque()
        if "velocity" in stages:
            self.stage_velocity()
        if "position" in stages:
            self.stage_position()


# --------------------------------------------------------------------------
# Entry point
# --------------------------------------------------------------------------
def build_parser():
    p = argparse.ArgumentParser(
        description="Miniata closed-loop ceiling characterization",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--port", default="/dev/ttyACM0", help="serial port (USART1 @ 250000)")
    p.add_argument("--baud", type=int, default=250000)
    p.add_argument(
        "--stages",
        default="torque,velocity,position",
        help="comma-separated subset of torque,velocity,position",
    )
    p.add_argument("--dwell", type=float, default=1.0,
                   help="velocity dwell per step (>=1.0 s for 20 Hz telemetry)")
    p.add_argument("--torque-dwell", type=float, default=1.2,
                   help="torque dwell per step; together with the 0.2 s gap this is "
                        "the duty cycle the stator's thermal survival rests on")
    p.add_argument("--rail", type=float, default=MAX_RAIL_V, help="supply rail voltage")
    p.add_argument("--winding-ohm", type=float, default=WINDING_OHM,
                   help="motor phase resistance for the current estimate")

    p.add_argument("--torque-min-v", type=float, default=0.5)
    p.add_argument("--torque-max-v", type=float, default=4.0)
    p.add_argument("--torque-step-v", type=float, default=0.5)
    p.add_argument("--torque-ceiling-v", type=float, default=4.5,
                   help="lim_volt during the torque stage (not saved to flash)")

    p.add_argument("--vel-start", type=float, default=5.0)
    p.add_argument("--vel-max", type=float, default=100.0)
    p.add_argument("--vel-step", type=float, default=5.0)

    p.add_argument("--position-ceiling-v", type=float, default=3.0)
    p.add_argument("--position-dwell", type=float, default=2.5)
    p.add_argument("--direct-targets", type=float, nargs="*",
                   default=[1.571, -1.571, 0.0, 3.142])
    p.add_argument("--trap-moves", type=float, nargs="*",
                   default=[3.142, 10.0, 30.0, -3.142, 15.0, 50.0, 0.0, 10.0, 30.0],
                   help="flat triples target vmax amax")

    p.add_argument("--report", default=None,
                   help="JSON summary path (default: characterize_<UTC timestamp>.json in "
                        "the current directory)")
    p.add_argument("--no-report", action="store_true",
                   help="skip writing the JSON summary entirely")
    return p


def default_report_path():
    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    return f"characterize_{stamp}.json"


def main(argv=None):
    args = build_parser().parse_args(argv)

    stages = [s.strip() for s in args.stages.split(",") if s.strip()]
    unknown = [s for s in stages if s not in ("torque", "velocity", "position")]
    if unknown:
        sys.exit(f"unknown stage(s): {', '.join(unknown)}")
    if args.dwell < 1.0:
        print(f"warning: --dwell {args.dwell}s gives <20 telemetry samples per step",
              file=sys.stderr)
    if len(args.trap_moves) % 3 != 0:
        sys.exit("--trap-moves needs flat triples: target vmax amax")

    trap_moves = [
        tuple(args.trap_moves[i:i + 3]) for i in range(0, len(args.trap_moves), 3)
    ]

    client = MiniataClient(args.port, args.baud)
    runner = Runner(client, args)
    runner.args.trap_moves = trap_moves

    status = 0
    try:
        runner.run(stages)
    except ProtocolError as exc:
        print(f"\nFAILED: {exc}", file=sys.stderr)
        status = 1
    except KeyboardInterrupt:
        print("\nInterrupted by user.", file=sys.stderr)
        status = 130
    finally:
        confirmed, seen = client.disarm()
        if confirmed:
            print("\nMotor disarmed (arm:0 confirmed).")
        else:
            print(f"\nWARNING: disarm NOT confirmed (last arm state: {seen}). "
                  f"Power down before touching the motor.", file=sys.stderr)
            status = status or 3
        client.close()

        print_summary(runner.results)
        # The measured ceiling is this run's only deliverable, so persist it by
        # default rather than leaving it in scrollback.
        if not args.no_report:
            path = args.report or default_report_path()
            with open(path, "w") as fh:
                json.dump(_json_safe(runner.results), fh, indent=2)
            print(f"\nJSON report written to {path}")

    return status


def _json_safe(obj):
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    if isinstance(obj, dict):
        return {k: _json_safe(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_json_safe(v) for v in obj]
    return obj


def print_summary(results):
    print("\n" + "=" * 74)
    print("CHARACTERIZATION SUMMARY")
    print("=" * 74)
    if results["torque"]:
        spun = sum(1 for e in results["torque"] if not e["stalled"])
        print(f"  Torque    : {spun}/{len(results['torque'])} steps produced motion")
    if results["ceiling"]:
        c = results["ceiling"]
        print(f"  Velocity  : ceiling {c['out_vel']:.2f} rad/s output "
              f"({c['out_rpm']:.0f} rpm), {c['elec_hz']:.0f} Hz electrical")
        print(f"              limited by {c['mechanism']}")
    for entry in results["position"]:
        print(f"  Position  : {entry['mode']:9s} target {entry['target']:+7.3f} "
              f"error {entry['error_rad']:+7.3f} rad ({entry['error_deg']:+6.1f} deg)")
    print("=" * 74)


if __name__ == "__main__":
    sys.exit(main())
