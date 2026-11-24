"""Simulated GNSS receiver for the ESP32-S3 speed tracker.

  python gnss_sim.py list
  python gnss_sim.py sil [scenario ...]           run the firmware on this PC
  python gnss_sim.py ports
  python gnss_sim.py bench <scenario> --port COM5  feed a real tracker over UART
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

from scenarios import BY_NAME, SCENARIOS, Command, Hold, Scenario, Simulator, Wait

HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent / "src" / "main.cpp"
SIL_DIR = HERE / "sil"
SIL_EXE = HERE / "build" / "esp32_sil.exe"
GPS_BAUD_RATE = 230400            # must match GPS_BAUD_RATE in src/main.cpp
MAX_NOTIFICATION_BYTES = 509      # ATT MTU 512 negotiated by the app, minus 3


# --- Software in the loop ------------------------------------------------------

def build_sil() -> Path:
    """Compile src/main.cpp with the PC harness when any source is newer."""
    sources = [FIRMWARE, *SIL_DIR.rglob("*.cpp"), *SIL_DIR.rglob("*.h")]
    if SIL_EXE.exists() and all(s.stat().st_mtime < SIL_EXE.stat().st_mtime for s in sources):
        return SIL_EXE

    compiler = os.environ.get("CXX") or shutil.which("g++")
    if compiler is None:
        sys.exit("g++ not found. Install MinGW-w64 GCC (see README) or set CXX.")
    SIL_EXE.parent.mkdir(exist_ok=True)
    print(f"Compiling {FIRMWARE.relative_to(HERE.parent)} for the PC ...")
    subprocess.run(
        # -static: no dependency on whichever libstdc++ DLL is first on PATH.
        [compiler, "-std=c++17", "-O2", "-Wall", "-static", f"-I{SIL_DIR / 'stubs'}",
         str(SIL_DIR / "sil_main.cpp"), "-o", str(SIL_EXE)],
        check=True,
    )
    return SIL_EXE


def sil_timeline(sc: Scenario) -> tuple[list[str], Simulator]:
    """The phone connects at 0.1 s and configures the goal; then the scenario
    runs, followed by 10 s standstill so the run buffer transfer can finish."""
    sim = Simulator(sc)
    events = [(100, "CONNECT")]
    steps = [Hold(0.2), *sc.setup_commands(), Hold(0.3), *sc.steps, Hold(10)]
    for out in sim.run(steps):
        if out.kind == "frame":
            events.append((out.t_ms, f"UBX {out.data.hex()}"))
        elif out.kind == "command":
            events.append((out.t_ms, f"CMD {out.data}"))
    # Frames arrive RX_DELAY_MS after their epoch, so sort by arrival time.
    # The sort is stable: events with the same time keep their order.
    events.sort(key=lambda event: event[0])
    lines = [f"{t} {text}" for t, text in events]
    lines.append(f"{events[-1][0] + 1} END")
    return lines, sim


def run_sil(sc: Scenario, out_dir: Path) -> dict:
    exe = build_sil()
    lines, sim = sil_timeline(sc)
    out_dir.mkdir(parents=True, exist_ok=True)
    timeline = out_dir / f"{sc.name}.timeline.txt"
    timeline.write_text("\n".join(lines) + "\n")
    result = subprocess.run([str(exe), str(timeline)], capture_output=True, text=True,
                            check=True)

    messages, logs = [], []
    for line in result.stdout.splitlines():
        kind, ms, text = (line.split(" ", 2) + [""])[:3]
        if kind == "BLE":
            messages.append({"ms": int(ms), "bytes": len(text.encode()), "data": json.loads(text)})
        elif kind == "LOG":
            logs.append((int(ms), text))

    report = analyse(sc, sim, messages, logs)
    with open(out_dir / f"{sc.name}.ble.jsonl", "w") as f:
        for m in messages:
            f.write(json.dumps({"ms": m["ms"], "data": m["data"]}) + "\n")
    (out_dir / f"{sc.name}.log").write_text("".join(f"{ms} {t}\n" for ms, t in logs))
    (out_dir / f"{sc.name}.truth.json").write_text(json.dumps({
        "scenario": sc.name,
        "description": sc.description,
        "goal": sc.goal,
        "rollout": sc.rollout,
        "gradePercent": sc.grade_percent,
        "speedNoiseMs": sc.speed_noise_ms,
        "expect": sc.expect,
        "observed": report["observed"],
        "expected": sim.launches[0].expected(sc) if sim.launches else None,
    }, indent=2))
    return report


def analyse(sc: Scenario, sim: Simulator, messages: list, logs: list) -> dict:
    telemetry = [m for m in messages if "type" not in m["data"]]
    summaries = [m["data"] for m in messages if m["data"].get("type") == "run_summary"]
    samples = [s for m in messages if m["data"].get("type") == "run_samples"
               for s in m["data"]["samples"]]

    states, last = [], None
    for m in telemetry:
        if m["data"]["st"] != last:
            last = m["data"]["st"]
            states.append((m["ms"], last))

    if summaries:
        observed = summaries[0]["endReason"]
    elif any(st == "TIMING" for _, st in states):
        observed = "cancelled"
    else:
        observed = "no-run"

    final = telemetry[-1]["data"] if telemetry else {}
    goal_kind = final.get("goalType")
    goal_value = final.get("targetSpeed" if goal_kind == "speed" else "targetDistance")
    final_goal = f"{goal_kind}:{goal_value:g}" if goal_kind else None

    problems = []
    if observed != sc.expect:
        problems.append(f"expected {sc.expect}, observed {observed}")
    if sc.expect_goal and final_goal != sc.expect_goal:
        problems.append(f"expected goal {sc.expect_goal}, device reports {final_goal}")
    if summaries and len(samples) != summaries[0]["sampleCount"]:
        problems.append(f"received {len(samples)} of {summaries[0]['sampleCount']} samples")
    biggest = max((m["bytes"] for m in messages), default=0)
    if biggest > MAX_NOTIFICATION_BYTES:
        problems.append(f"notification of {biggest} B exceeds {MAX_NOTIFICATION_BYTES} B")

    return {
        "scenario": sc,
        "observed": observed,
        "states": states,
        "logs": logs,
        "summary": summaries[0] if summaries else None,
        "samples": samples,
        "final_goal": final_goal,
        "telemetry_hz": telemetry_rate(telemetry),
        "max_notification": biggest,
        "expected": sim.launches[0].expected(sc) if sim.launches else None,
        "problems": problems,
    }


def telemetry_rate(telemetry: list) -> float:
    if len(telemetry) < 2:
        return 0.0
    return (len(telemetry) - 1) * 1000 / (telemetry[-1]["ms"] - telemetry[0]["ms"])


def print_report(r: dict):
    sc = r["scenario"]
    print(f"\n== {sc.name}: {sc.description}")
    print("   states:   " + "  ".join(f"{ms / 1000:.2f}s {st}" for ms, st in r["states"]))
    for ms, text in r["logs"]:
        if not text.startswith(("Received command", "BLE ", "Initializing", "Device name",
                                "Waiting for", "System initialized", "Commands:", "Ping")):
            print(f"   firmware: {ms / 1000:.2f}s {text}")
    s = r["summary"]
    if s:
        times = [x[0] for x in r["samples"]]
        gap_ms = max((b - a for a, b in zip(times, times[1:])), default=0) * 1000
        print(f"   summary:  end={s['endReason']} time={s['totalTime']:.3f}s "
              f"max={s['maxSpeed']:.2f}km/h distance={s['totalDistance']:.2f}m "
              f"samples={len(r['samples'])}/{s['sampleCount']} largest sample gap={gap_ms:.0f}ms")
    exp = r["expected"]
    if exp and s:
        shown = {k: v for k, v in exp.items() if v is not None}
        print("   truth:    " + "  ".join(f"{k}={v:g}" for k, v in shown.items()))
    print(f"   telemetry {r['telemetry_hz']:.1f} Hz, largest notification {r['max_notification']} B")
    verdict = "PASS" if not r["problems"] else "FAIL: " + "; ".join(r["problems"])
    print(f"   expected {sc.expect}, observed {r['observed']} -> {verdict}")


def cmd_sil(args):
    names = args.scenarios or [s.name for s in SCENARIOS]
    unknown = [n for n in names if n not in BY_NAME]
    if unknown:
        sys.exit(f"Unknown scenario(s): {', '.join(unknown)}. See: python gnss_sim.py list")

    reports = []
    for name in names:
        report = run_sil(BY_NAME[name], Path(args.out))
        print_report(report)
        reports.append(report)

    print("\nScenario                    Expected   Observed   Result")
    for r in reports:
        print(f"{r['scenario'].name:<27} {r['scenario'].expect:<10} {r['observed']:<10} "
              f"{'PASS' if not r['problems'] else 'FAIL'}")
    failed = sum(1 for r in reports if r["problems"])
    print(f"\n{len(reports) - failed}/{len(reports)} passed. Outputs in {args.out}")
    sys.exit(1 if failed else 0)


# --- Bench: real tracker, simulated receiver --------------------------------------

def operator_prompt(command: str) -> str | None:
    """What the operator does in the app for a command; None if the app cannot send it."""
    if command in ("ARM", "STOP", "RESET"):
        button = {"ARM": "ARM SYSTEM", "STOP": "SAVE", "RESET": "RESET"}[command]
        return f"Tap {button} in the app"
    if command.startswith("GOAL:SPEED:"):
        return f"Set goal: Speed {command[11:]} km/h"
    if command.startswith("GOAL:DIST:"):
        return f"Set goal: Distance {command[10:]} m"
    if command in ("ROLLOUT:0", "ROLLOUT:1"):
        return f"Turn 1 ft rollout {'on' if command.endswith('1') else 'off'}"
    return None


def cmd_bench(args):
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is required: python -m pip install pyserial")

    sc = BY_NAME.get(args.scenario)
    if sc is None:
        sys.exit(f"Unknown scenario {args.scenario}. See: python gnss_sim.py list")

    enter = threading.Event()

    def read_enter():
        for _ in sys.stdin:
            enter.set()

    threading.Thread(target=read_enter, daemon=True).start()
    sim = Simulator(sc, keep_waiting=lambda: not enter.is_set())
    first = [Wait("Connect the app to the tracker, then press Enter"), *sc.setup_commands()]
    again = [Wait("Press Enter to run the scenario again (Ctrl+C stops)")]

    # A frame takes 4 ms on the wire; a write that is not done in 1 s means the
    # port has stalled. Without a timeout the write blocks forever, even Ctrl+C.
    try:
        port = serial.Serial(args.port, GPS_BAUD_RATE, write_timeout=1)
    except serial.SerialException as e:
        sys.exit(f"Cannot open {args.port}: {e}\nSee: python gnss_sim.py ports")
    print(f"Streaming '{sc.name}' to {args.port} at {GPS_BAUD_RATE} baud, 25 Hz.")
    print(sc.description)
    start = time.perf_counter()
    try:
        launches_shown = 0
        steps = first + sc.steps
        while True:
            for out in sim.run(steps):
                if out.kind == "frame":
                    delay = start + out.t_ms / 1000 - time.perf_counter()
                    if delay > 0:
                        time.sleep(delay)
                    port.write(out.data)
                    continue
                if out.kind == "wait":
                    prompt = out.data
                else:
                    action = operator_prompt(out.data)
                    prompt = action and f"{action}, then press Enter"
                if prompt is None:
                    print(f"  (skipped '{out.data}': the app cannot send it)")
                    enter.set()
                else:
                    enter.clear()
                    print(f"> {prompt}")
            for launch in sim.launches[launches_shown:]:
                shown = {k: v for k, v in launch.expected(sc).items() if v is not None}
                print("Expected results: " + "  ".join(f"{k}={v:g}" for k, v in shown.items()))
            launches_shown = len(sim.launches)
            steps = again + sc.steps
    except KeyboardInterrupt:
        print("Stopped.")
    except serial.SerialException as e:
        print(f"Serial port {args.port} failed: {e}")
    finally:
        port.close()


def cmd_ports(_args):
    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is required: python -m pip install pyserial")
    for p in list_ports.comports():
        print(f"{p.device:<8} {p.description}")


def cmd_list(_args):
    for s in SCENARIOS:
        print(f"{s.name:<27} {s.expect:<10} {s.description}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("list", help="list scenarios").set_defaults(func=cmd_list)
    sil = sub.add_parser("sil", help="run the firmware on this PC with simulated GNSS")
    sil.add_argument("scenarios", nargs="*", help="scenario names (default: all)")
    sil.add_argument("--out", default=str(HERE / "out"), help="output directory")
    sil.set_defaults(func=cmd_sil)
    sub.add_parser("ports", help="list serial ports").set_defaults(func=cmd_ports)
    bench = sub.add_parser("bench", help="stream a scenario to a real tracker")
    bench.add_argument("scenario")
    bench.add_argument("--port", required=True, help="serial port, e.g. COM5")
    bench.set_defaults(func=cmd_bench)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
