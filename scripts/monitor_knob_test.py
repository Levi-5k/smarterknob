#!/usr/bin/env python3
"""
Live SmartKnob Turn & Inertia Telemetry Test

Connects to SmartKnob over USB serial in plaintext mode, enables 40 Hz motor
telemetry ('T'), streams real-time physics/torque data as you turn or flick the
knob, and prints a summary report of peak speed, flywheel coasting, torque,
detent clutch scaling, and endstop hits.
"""

import argparse
import re
import sys
import time
from dataclasses import dataclass, field
from typing import List, Optional

import serial
import serial.tools.list_ports

TELEM_RE = re.compile(
    r"TELEM\s+"
    r"t=(?P<t>\d+)\s+"
    r"pos=(?P<pos>-?\d+)\s+"
    r"sub=(?P<sub>-?\d+\.\d+)\s+"
    r"ang=(?P<ang>-?\d+\.\d+)\s+"
    r"vel=(?P<vel>-?\d+\.\d+)\s+"
    r"v_lpf=(?P<v_lpf>-?\d+\.\d+)\s+"
    r"v_virt=(?P<v_virt>-?\d+\.\d+)\s+"
    r"t_det=(?P<t_det>-?\d+\.\d+)\s+"
    r"t_iner=(?P<t_iner>-?\d+\.\d+)\s+"
    r"t_tot=(?P<t_tot>-?\d+\.\d+)\s+"
    r"d_scl=(?P<d_scl>-?\d+\.\d+)\s+"
    r"oob=(?P<oob>\d+)"
    r"(?:\s+vib=(?P<vib>-?\d+\.\d+))?"
)


@dataclass
class TelemetrySample:
    t_ms: int
    pos: int
    sub: float
    ang: float
    vel: float
    v_lpf: float
    v_virt: float
    t_det: float
    t_iner: float
    t_tot: float
    d_scl: float
    oob: int
    vib: float = 0.0


@dataclass
class SessionSummary:
    samples: List[TelemetrySample] = field(default_factory=list)
    mode_changes: List[str] = field(default_factory=list)

    def print_report(self) -> None:
        print("\n" + "=" * 78)
        print("SMARTKNOB TURN TELEMETRY SUMMARY")
        print("=" * 78)
        if not self.samples:
            print("No TELEM samples received. Make sure the latest firmware is flashed.")
            return

        positions = [s.pos for s in self.samples]
        angles = [s.ang for s in self.samples]
        vels = [abs(s.vel) for s in self.samples]
        v_lpfs = [abs(s.v_lpf) for s in self.samples]
        v_virts = [abs(s.v_virt) for s in self.samples]
        torques = [abs(s.t_tot) for s in self.samples]
        iner_torques = [abs(s.t_iner) for s in self.samples]
        det_torques = [abs(s.t_det) for s in self.samples]
        coast_samples = [s for s in self.samples if abs(s.v_virt) > 0.01]
        oob_samples = [s for s in self.samples if s.oob != 0]

        duration_s = max(0.0, (self.samples[-1].t_ms - self.samples[0].t_ms) / 1000.0)
        pos_delta = max(positions) - min(positions)
        ang_delta_deg = (max(angles) - min(angles)) * 57.2957795

        print(f"Samples captured : {len(self.samples)} over {duration_s:.2f}s")
        print(f"Position range   : [{min(positions)}, {max(positions)}] (span: {pos_delta} steps)")
        print(f"Angle traveled   : [{min(angles):.2f}, {max(angles):.2f}] rad ({ang_delta_deg:.1f} deg span)")
        print(f"Peak shaft speed : raw={max(vels):.2f} rad/s | filtered={max(v_lpfs):.2f} rad/s")
        print(f"Peak flywheel    : v_virt={max(v_virts):.2f} rad/s ({len(coast_samples)} samples coasting)")
        print(
            f"Peak torque cmd  : total={max(torques):.2f}V | "
            f"inertia={max(iner_torques):.2f}V | detent={max(det_torques):.2f}V"
        )
        print(f"Endstop hits     : {len(oob_samples)} samples out-of-bounds")
        if self.mode_changes:
            print(f"Mode changes     : {' -> '.join(self.mode_changes)}")
        print("=" * 78)


def find_default_port() -> Optional[str]:
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    for p in ports:
        desc = (p.description or "").upper()
        if any(tag in desc for tag in ("CH340", "CP210", "USB", "SERIAL", "UART")):
            return p.device
    return ports[0].device


def bar(val: float, limit: float, width: int = 12) -> str:
    half = width // 2
    norm = max(-1.0, min(1.0, val / limit)) if limit > 0 else 0.0
    ticks = int(round(norm * half))
    chars = [" "] * width
    chars[half] = "|"
    if ticks > 0:
        for i in range(half + 1, min(width, half + 1 + ticks)):
            chars[i] = ">"
    elif ticks < 0:
        for i in range(max(0, half + ticks), half):
            chars[i] = "<"
    return "".join(chars)


def main() -> int:
    parser = argparse.ArgumentParser(description="Monitor SmartKnob physics & torque while turning.")
    parser.add_argument("--port", default=None, help="Serial port (e.g. COM17). Auto-detected if omitted.")
    parser.add_argument("--baud", type=int, default=921600, help="Baud rate (default: 921600).")
    parser.add_argument("--duration", type=float, default=15.0, help="Capture duration in seconds (0 = until Ctrl+C).")
    parser.add_argument("--switch-mode", action="store_true", help="Send <Space> on start to advance mode.")
    parser.add_argument("--invert", action="store_true", help="Send 'I' on start to toggle rotation direction.")
    args = parser.parse_args()

    port = args.port or find_default_port()
    if not port:
        print("ERROR: No serial port found!", file=sys.stderr)
        return 1

    print(f"Opening {port} @ {args.baud} baud...")
    summary = SessionSummary()
    telemetry_on = False

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = args.baud
    ser.timeout = 0.05
    ser.dtr = False
    ser.rts = False
    ser.open()

    try:
        ser.reset_input_buffer()
        time.sleep(0.25)

        if args.invert:
            ser.write(b"I")
            time.sleep(0.05)
        if args.switch_mode:
            ser.write(b" ")
            time.sleep(0.05)

        # Enable live telemetry
        ser.write(b"T")
        ser.flush()
        last_telem_request = time.monotonic()

        print(
            "\nTurn or flick the knob now!\n"
            "Columns: pos(sub) | v_lpf / v_virt (rad/s) | torque: det + iner = tot (V) | flags\n"
            + "-" * 86
        )

        start = time.monotonic()
        last_print_sample: Optional[TelemetrySample] = None
        try:
            while True:
                now = time.monotonic()
                if args.duration > 0 and (now - start) >= args.duration:
                    break

                # If ESP32 rebooted on port open and hasn't acked 'T' yet, retry once ready
                if not telemetry_on and (now - last_telem_request) > 0.6:
                    ser.write(b"T")
                    ser.flush()
                    last_telem_request = now

                raw = ser.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if "Telemetry: ON" in line:
                    telemetry_on = True
                    continue
                if "Telemetry: OFF" in line:
                    if not telemetry_on:
                        ser.write(b"T")
                        ser.flush()
                        last_telem_request = now
                    continue

                if "Changing config to" in line:
                    summary.mode_changes.append(line.replace("LOG: ", ""))
                    print(f"\n>>> {line}")
                    continue

                if line.startswith("STATE:"):
                    if not telemetry_on:
                        print(f"  {line}")
                    continue

                match = TELEM_RE.search(line)
                if match:
                    telemetry_on = True
                    s = TelemetrySample(
                        t_ms=int(match.group("t")),
                        pos=int(match.group("pos")),
                        sub=float(match.group("sub")),
                        ang=float(match.group("ang")),
                        vel=float(match.group("vel")),
                        v_lpf=float(match.group("v_lpf")),
                        v_virt=float(match.group("v_virt")),
                        t_det=float(match.group("t_det")),
                        t_iner=float(match.group("t_iner")),
                        t_tot=float(match.group("t_tot")),
                        d_scl=float(match.group("d_scl")),
                        oob=int(match.group("oob")),
                        vib=float(match.group("vib")) if match.group("vib") else 0.0,
                    )
                    summary.samples.append(s)

                    active = (
                        abs(s.v_lpf) > 0.15
                        or abs(s.v_virt) > 0.01
                        or abs(s.t_tot) > 0.15
                        or s.vib > 0.02
                        or last_print_sample is None
                        or s.pos != last_print_sample.pos
                    )
                    if active:
                        flags = []
                        if abs(s.v_virt) > 0.01:
                            flags.append("COAST")
                        if s.d_scl < 0.99:
                            flags.append(f"CLUTCH:{s.d_scl:.2f}")
                        if s.oob:
                            flags.append("ENDSTOP")
                        if s.vib > 0.02:
                            flags.append(f"VIB_SUPP:{s.vib:.2f}")
                        flag_str = " ".join(flags) if flags else "idle/hold"
                        vel_bar = bar(s.v_lpf, 25.0, 13)
                        print(
                            f"pos={s.pos:4d} ({s.sub:+0.2f}) | "
                            f"v={s.v_lpf:+6.2f} virt={s.v_virt:+6.2f} [{vel_bar}] | "
                            f"T: det={s.t_det:+5.2f} + iner={s.t_iner:+5.2f} = {s.t_tot:+5.2f}V | "
                            f"{flag_str}"
                        )
                        last_print_sample = s
                elif not line.startswith("LOG: HX711") and not line.startswith("LOG: millilux") and "" not in line:
                    print(f"  {line}")

        except KeyboardInterrupt:
            print("\nStopped by user.")
        finally:
            if telemetry_on:
                ser.write(b"T")
                ser.flush()
    finally:
        ser.close()

    summary.print_report()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
