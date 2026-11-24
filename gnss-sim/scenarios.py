"""Driving scenarios and the simulator that turns them into timed NAV-PVT frames.

The vehicle motion is integrated with a 0.1 ms step, independent of the 25 Hz
receiver rate, so the true crossing times (0-100 km/h, 1/4 mile, ...) are known
far more precisely than the system under test can measure them.
"""

import random
from dataclasses import dataclass, field

from navpvt import GPS_WEEK_MS, Epoch, frame, nav_pvt_frame, nav_pvt_payload

EPOCH_MS = 40                 # 25 Hz, same as CFG-RATE-MEAS and the firmware
TICKS_PER_MS = 10             # physics step 0.1 ms
TICK_S = 0.001 / TICKS_PER_MS
RX_DELAY_MS = 5               # receiver output latency after the epoch
ROLLOUT_M = 0.3048
QUARTER_MILE_M = 402.336
MPH60_KMH = 96.56             # same threshold the app uses

# Car-like acceleration: traction-limited at low speed, power-limited later,
# with three short gear shifts. 0-100 km/h takes about 5.0 s.
SHIFT_SPEEDS_MS = (13.5, 24.0, 34.5)
SHIFT_S = 0.28


def car_accel(speed_ms: float) -> float:
    return min(6.2, 9.0 * (1 - speed_ms / 68))


# --- Scenario steps -------------------------------------------------------

@dataclass
class Hold:
    """Keep the current speed (stand still when stopped)."""
    seconds: float


@dataclass
class Accelerate:
    to_kmh: float
    accel: float | None = None    # constant m/s^2; None = car-like profile


@dataclass
class Brake:
    to_kmh: float = 0.0
    decel: float = 7.0


@dataclass
class Command:
    """A command the app writes to the device, e.g. ARM, STOP, GOAL:SPEED:100."""
    text: str


@dataclass
class Wait:
    """Bench mode only: keep streaming until the operator presses Enter."""
    prompt: str


# Receiver faults. Each one affects the epochs that follow it.

@dataclass
class Gap:
    """The receiver sends nothing."""
    seconds: float


@dataclass
class FixLoss:
    """The receiver reports no fix."""
    seconds: float


@dataclass
class BadChecksum:
    count: int = 1


@dataclass
class BadLength:
    """One NAV-PVT frame with a truncated payload (valid checksum)."""


@dataclass
class Duplicate:
    """The next epoch is sent twice with the same iTOW."""


@dataclass
class Spike:
    """The next epoch reports a speed outlier."""
    kmh: float


@dataclass
class Scenario:
    name: str
    description: str
    steps: list
    expect: str                    # goal, stop, timeout, cancelled or no-run
    goal: str = "speed:100"        # speed:<km/h> or distance:<m>
    rollout: bool = False
    grade_percent: float = 0.0
    speed_noise_ms: float = 0.0    # 1-sigma noise on reported speed
    fix_type: int = 3              # 3 = 3D fix, 2 = 2D fix (no usable height)
    start_itow_ms: int = 300_000_000
    expect_goal: str | None = None  # goal the device must report at the end

    @property
    def goal_kind(self) -> str:
        return self.goal.split(":")[0]

    @property
    def goal_value(self) -> float:
        return float(self.goal.split(":")[1])

    def setup_commands(self) -> list:
        """Commands the app sends after connecting to configure the run."""
        goal = (f"GOAL:SPEED:{self.goal_value:g}" if self.goal_kind == "speed"
                else f"GOAL:DIST:{self.goal_value:g}")
        return [Command(goal), Command(f"ROLLOUT:{int(self.rollout)}")]


# --- Ground truth ----------------------------------------------------------

@dataclass
class Launch:
    """True trajectory marks of one launch from standstill."""
    start_s: float
    start_itow_ms: int
    speed_marks: dict                                   # km/h -> time from launch start
    distance_marks: dict                                # m -> (time, km/h)
    seen: set = field(default_factory=set)

    def expected(self, scenario: Scenario) -> dict:
        """Results a perfect system would report, named like the app's RunMetrics."""
        rollout = scenario.rollout
        rollout_mark = self.distance_marks.get(ROLLOUT_M)
        offset = (rollout_mark[0] if rollout_mark else None) if rollout else 0.0
        extra = ROLLOUT_M if rollout else 0.0
        target_kmh = scenario.goal_value if scenario.goal_kind == "speed" else 100.0

        def speed_time(kmh):
            t = self.speed_marks.get(kmh)
            return None if t is None or offset is None else round(t - offset, 4)

        def distance(m):
            mark = self.distance_marks.get(round(m + extra, 4))
            if mark is None or offset is None:
                return None, None
            return round(mark[0] - offset, 4), round(mark[1], 3)

        quarter_time, quarter_trap = distance(QUARTER_MILE_M)
        result = {
            "zeroTo50": speed_time(50.0),
            "zeroToTarget": speed_time(target_kmh),
            "zeroTo60Mph": speed_time(MPH60_KMH),
            "quarterMileTime": quarter_time,
            "quarterMileTrapSpeed": quarter_trap,
            "rolloutTime": round(offset, 4) if rollout and offset is not None else None,
            "averageGradePercent": scenario.grade_percent if scenario.fix_type == 3 else None,
        }
        if scenario.goal_kind == "distance":
            result["targetDistanceTime"], result["targetDistanceTrapSpeed"] = distance(
                scenario.goal_value)
        return result


# --- Simulator ---------------------------------------------------------------

@dataclass
class Output:
    t_ms: int
    kind: str          # frame, command or wait
    data: bytes | str


class Simulator:
    """Integrates the vehicle motion and yields receiver frames in time order.

    keep_waiting is polled after every command and wait step; bench mode uses it
    to keep streaming the current motion until the operator presses Enter.
    """

    def __init__(self, scenario: Scenario, keep_waiting=lambda: False, seed: int = 1):
        self.sc = scenario
        self.keep_waiting = keep_waiting
        self.rng = random.Random(seed)
        self.ticks = 0
        self.v = 0.0
        self.s = 0.0
        self.shift_until_s = -1.0
        self.launches: list[Launch] = []
        self.launch: Launch | None = None
        self.launch_s0 = 0.0
        # Pending receiver faults.
        self.mute_until_ms = -1
        self.nofix_until_ms = -1
        self.bad_checksums = 0
        self.bad_length = False
        self.duplicate = False
        self.spike_kmh = 0.0

    @property
    def t_s(self) -> float:
        return self.ticks * TICK_S

    @property
    def t_ms(self) -> int:
        return self.ticks // TICKS_PER_MS

    def run(self, steps: list):
        for step in steps:
            yield from self._step(step)

    def _step(self, step):
        if isinstance(step, Hold):
            end = self.ticks + round(step.seconds * 1000 * TICKS_PER_MS)
            while self.ticks < end:
                yield from self._tick(0.0)
        elif isinstance(step, Accelerate):
            if self.v == 0.0:
                self._start_launch()
            while self.v * 3.6 < step.to_kmh:
                yield from self._tick(self._accel(step.accel))
        elif isinstance(step, Brake):
            while self.v * 3.6 > step.to_kmh:
                yield from self._tick(-step.decel)
        elif isinstance(step, (Command, Wait)):
            kind = "command" if isinstance(step, Command) else "wait"
            yield Output(self.t_ms, kind, step.text if kind == "command" else step.prompt)
            while self.keep_waiting():
                yield from self._tick(0.0)
        elif isinstance(step, Gap):
            self.mute_until_ms = self.t_ms + round(step.seconds * 1000)
        elif isinstance(step, FixLoss):
            self.nofix_until_ms = self.t_ms + round(step.seconds * 1000)
        elif isinstance(step, BadChecksum):
            self.bad_checksums += step.count
        elif isinstance(step, BadLength):
            self.bad_length = True
        elif isinstance(step, Duplicate):
            self.duplicate = True
        elif isinstance(step, Spike):
            self.spike_kmh = step.kmh
        else:
            raise ValueError(f"Unknown step {step!r}")

    def _accel(self, constant):
        if constant is not None:
            return constant
        a = car_accel(self.v)
        return a * 0.15 if self.t_s < self.shift_until_s else a

    def _start_launch(self):
        sc = self.sc
        speeds = {50.0, MPH60_KMH, sc.goal_value if sc.goal_kind == "speed" else 100.0}
        distances = {ROLLOUT_M, QUARTER_MILE_M, QUARTER_MILE_M + ROLLOUT_M}
        if sc.goal_kind == "distance":
            distances |= {sc.goal_value, sc.goal_value + ROLLOUT_M}
        self.launch = Launch(
            start_s=self.t_s,
            start_itow_ms=(sc.start_itow_ms + self.t_ms) % GPS_WEEK_MS,
            speed_marks={kmh: None for kmh in speeds},
            distance_marks={round(m, 4): None for m in distances},
        )
        self.launches.append(self.launch)
        self.launch_s0 = self.s

    def _tick(self, accel: float):
        v0, s0 = self.v, self.s
        v1 = max(0.0, v0 + accel * TICK_S)
        self.v = v1
        self.s = s0 + (v0 + v1) / 2 * TICK_S
        self.ticks += 1

        for shift in SHIFT_SPEEDS_MS:
            if v0 < shift <= v1:
                self.shift_until_s = self.t_s + SHIFT_S
        self._record_marks(v0, v1, s0)

        if self.ticks % (EPOCH_MS * TICKS_PER_MS) == 0:
            yield from self._epoch()

    def _record_marks(self, v0, v1, s0):
        launch = self.launch
        if launch is None:
            return
        t0 = self.t_s - TICK_S - launch.start_s
        for kmh, t in launch.speed_marks.items():
            target = kmh / 3.6
            if t is None and v0 < target <= v1:
                launch.speed_marks[kmh] = t0 + TICK_S * (target - v0) / (v1 - v0)
        d0, d1 = s0 - self.launch_s0, self.s - self.launch_s0
        for m, mark in launch.distance_marks.items():
            if mark is None and d0 < m <= d1:
                r = (m - d0) / (d1 - d0)
                launch.distance_marks[m] = (t0 + TICK_S * r, (v0 + (v1 - v0) * r) * 3.6)

    def _epoch(self):
        sc = self.sc
        t_ms = self.t_ms
        if t_ms < self.mute_until_ms:
            return

        noise = sc.speed_noise_ms
        speed = max(0.0, self.v + self.rng.gauss(0, noise)) if noise else self.v
        speed += self.spike_kmh / 3.6
        self.spike_kmh = 0.0
        vel_down = -self.v * sc.grade_percent / 100
        if noise:
            vel_down += self.rng.gauss(0, noise / 2)

        no_fix = t_ms < self.nofix_until_ms
        epoch = Epoch(
            itow_ms=(sc.start_itow_ms + t_ms) % GPS_WEEK_MS,
            ground_speed_ms=speed,
            vel_down_ms=vel_down,
            fix_type=0 if no_fix else sc.fix_type,
            fix_ok=not no_fix,
            num_sv=3 if no_fix else 18,
            speed_acc_ms=max(0.1, 2 * noise),
        )

        if self.bad_length:
            data = frame(0x01, 0x07, nav_pvt_payload(epoch)[:84])
            self.bad_length = False
        else:
            data = nav_pvt_frame(epoch)
            if self.bad_checksums:
                data = data[:-2] + bytes(((data[-2] + 1) & 0xFF, data[-1]))
                self.bad_checksums -= 1

        yield Output(t_ms + RX_DELAY_MS, "frame", data)
        if self.duplicate:
            yield Output(t_ms + RX_DELAY_MS + 2, "frame", data)
            self.duplicate = False


# --- Scenario catalogue --------------------------------------------------------

def _launch(*middle, end_kmh=130.0, accel=None):
    """Stand, ARM, stand, the given steps (or a launch), brake and stand."""
    body = list(middle) or [Accelerate(end_kmh, accel)]
    return [Hold(2), Command("ARM"), Hold(1.5), *body, Brake(0), Hold(2)]


SCENARIOS = [
    Scenario("0-100", "Car-like launch, speed goal 100 km/h.",
             _launch(), expect="goal"),
    Scenario("0-100-rollout", "Car-like launch, speed goal 100 km/h, 1 ft rollout.",
             _launch(), expect="goal", rollout=True),
    Scenario("const-accel", "Constant 5 m/s^2; 0-100 km/h takes exactly 5.556 s.",
             _launch(accel=5.0), expect="goal"),
    Scenario("quarter-mile", "Distance goal 402.336 m.",
             _launch(end_kmh=200), expect="goal", goal="distance:402.336"),
    Scenario("quarter-mile-rollout", "Distance goal 402.336 m, 1 ft rollout.",
             _launch(end_kmh=200), expect="goal", goal="distance:402.336", rollout=True),
    Scenario("noisy-0-100", "Speed noise 0.1 m/s (1 sigma), as from a weak signal.",
             _launch(), expect="goal", speed_noise_ms=0.1),
    Scenario("grade-up-3", "Uphill road, grade +3 %.",
             _launch(), expect="goal", grade_percent=3.0),
    Scenario("grade-down-3", "Downhill road, grade -3 %.",
             _launch(), expect="goal", grade_percent=-3.0),
    Scenario("2d-fix", "Receiver has only a 2D fix on a +3 % road; no grade may be given.",
             _launch(), expect="goal", grade_percent=3.0, fix_type=2),
    Scenario("launch-mid-epoch", "Car-like launch starting 20 ms after a receiver epoch.",
             _launch(Hold(0.02), Accelerate(130)), expect="goal"),
    Scenario("hard-launch", "Constant 9 m/s^2 starting 20 ms after an epoch.",
             _launch(Hold(0.02), Accelerate(130, 9.0)), expect="goal"),
    Scenario("creep-launch", "Vehicle creeps at 0.6 m/s^2 up to 4 km/h before launching.",
             _launch(Accelerate(4, 0.6), Accelerate(130)), expect="goal"),
    Scenario("stop-early", "Driver taps SAVE at 80 km/h before the goal.",
             _launch(Accelerate(80), Command("STOP")), expect="stop"),
    Scenario("timeout", "Goal 100 km/h is never reached; the run ends after 60 s.",
             _launch(Accelerate(40, 1.0), Hold(65)), expect="timeout"),
    Scenario("arm-while-moving", "ARM is sent at 20 km/h and must be ignored.",
             [Hold(1), Accelerate(20, 2.0), Hold(1), Command("ARM"), Hold(1),
              Accelerate(110), Brake(0), Hold(2)], expect="no-run"),
    Scenario("reset-while-armed", "RESET in ARMED cancels the run before launch.",
             [Hold(2), Command("ARM"), Hold(1), Command("RESET"), Hold(1),
              Accelerate(110), Brake(0), Hold(2)], expect="no-run"),
    Scenario("goal-change-while-armed", "A new goal in ARMED returns the device to IDLE.",
             [Hold(2), Command("ARM"), Hold(1), Command("GOAL:SPEED:60"), Hold(1),
              Accelerate(110), Brake(0), Hold(2)], expect="no-run", expect_goal="speed:60"),
    Scenario("invalid-commands", "Out-of-range and malformed commands are rejected.",
             [Hold(1), Command("GOAL:SPEED:9999"), Command("GOAL:SPEED:abc"),
              Command("GOAL:DIST:0.1"), Command("ROLLOUT:2"), Command("ARM;RESET"),
              Command("x" * 200), Hold(1)], expect="no-run", expect_goal="speed:100"),
    Scenario("gap-1s", "Receiver sends nothing for 1 s during the run.",
             _launch(Accelerate(50), Gap(1.0), Accelerate(130)), expect="goal"),
    Scenario("gap-2.5s", "Receiver sends nothing for 2.5 s; the run must be cancelled.",
             _launch(Accelerate(50), Gap(2.5), Accelerate(130)), expect="cancelled"),
    Scenario("fix-loss", "Receiver reports no fix for 0.4 s during the run.",
             _launch(Accelerate(50), FixLoss(0.4), Accelerate(130)), expect="cancelled"),
    Scenario("bad-checksum", "Five consecutive frames with a wrong checksum.",
             _launch(Accelerate(50), BadChecksum(5), Accelerate(130)), expect="goal"),
    Scenario("bad-length", "One NAV-PVT frame with an 84-byte payload.",
             _launch(Accelerate(50), BadLength(), Accelerate(130)), expect="cancelled"),
    Scenario("duplicate-epoch", "Three epochs are sent twice with the same iTOW.",
             _launch(Accelerate(30), Duplicate(), Accelerate(50), Duplicate(),
                     Accelerate(70), Duplicate(), Accelerate(130)), expect="goal"),
    Scenario("speed-spike", "One epoch reports +40 km/h at 60 km/h.",
             _launch(Accelerate(60), Spike(40), Accelerate(130)), expect="goal"),
    Scenario("week-rollover", "GPS week (iTOW) rolls over to zero during the run.",
             _launch(), expect="goal", start_itow_ms=GPS_WEEK_MS - 5_000),
]

BY_NAME = {s.name: s for s in SCENARIOS}
