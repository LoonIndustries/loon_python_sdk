"""Step-response analysis for PID tuning.

    from loon_python_sdk import analyze_step
    response = arm.step_test(can_id=2, step_deg=20)
    print(analyze_step(response))
"""

from dataclasses import dataclass
from typing import List, Optional

from loon_python_sdk.enums import StepResponse


@dataclass
class StepMetrics:
    """The usual step-response figures. Times are ms after the move command;
    None means the motor never got there within the capture."""

    rise_time_ms: Optional[float]  # 10% -> 90% of the step
    overshoot_pct: float  # how far past the target it went, as % of the step
    peak_deg: float  # furthest position reached, in the step's direction
    peak_time_ms: Optional[float]
    settling_time_ms: Optional[float]  # stays within the tolerance band from here on
    steady_state_error_deg: float  # target - average of the last 10% of samples
    oscillations: int  # times it crossed the target after first reaching it
    tolerance_deg: float  # the settling band (+/-) used

    def summary(self) -> str:
        def ms(v):
            return "n/a" if v is None else f"{v:.0f} ms"

        return (
            f"rise {ms(self.rise_time_ms)}, overshoot {self.overshoot_pct:.1f}%, "
            f"settle {ms(self.settling_time_ms)} (+/-{self.tolerance_deg:.2f} deg), "
            f"error {self.steady_state_error_deg:+.2f} deg, {self.oscillations} oscillations"
        )


def _crossing_time(times: List[float], values: List[float], level: float) -> Optional[float]:
    """First time `values` reaches `level`, interpolated between samples."""
    for i, v in enumerate(values):
        if v >= level:
            if i == 0:
                return times[0]
            v0, t0 = values[i - 1], times[i - 1]
            return t0 + (level - v0) / (v - v0) * (times[i] - t0) if v != v0 else times[i]
    return None


def analyze_step(
    response: StepResponse, tolerance_pct: float = 2.0, min_tolerance_deg: float = 0.1
) -> StepMetrics:
    """Compute rise time, overshoot, settling time and steady-state error.

    Args:
        response: From Loon5Arm.step_test().
        tolerance_pct: Settling band as a percentage of the step size.
        min_tolerance_deg: The band is never narrower than this, so a small
            step isn't judged finer than the encoder can resolve.
    """
    step = response.target_deg - response.start_deg
    times = response.times_ms
    tolerance = max(abs(step) * tolerance_pct / 100.0, min_tolerance_deg)
    if not times or step == 0:
        return StepMetrics(None, 0.0, response.start_deg, None, None, step, 0, tolerance)

    # Progress along the step: 0 at the start, 1 at the target, whatever the direction.
    progress = [(p - response.start_deg) / step for p in response.positions_deg]

    t10 = _crossing_time(times, progress, 0.1)
    t90 = _crossing_time(times, progress, 0.9)
    rise = t90 - t10 if t10 is not None and t90 is not None else None

    peak_i = max(range(len(progress)), key=lambda i: progress[i])
    overshoot = max(0.0, progress[peak_i] - 1.0) * 100.0

    settling = None
    errors = [response.target_deg - p for p in response.positions_deg]
    if abs(errors[-1]) <= tolerance:
        settling = times[0]
        for i in range(len(errors) - 1, -1, -1):
            if abs(errors[i]) > tolerance:
                settling = times[i + 1]
                break

    tail = errors[-max(1, len(errors) // 10):]
    steady = sum(tail) / len(tail)

    # Count sign changes of the error once it first reaches the target,
    # ignoring wiggles inside the tolerance band.
    oscillations = 0
    last_sign = 0
    reached = False
    for e in errors:
        if not reached:
            reached = e * (1 if step > 0 else -1) <= 0
            last_sign = -1 if reached else 0
            continue
        if abs(e) <= tolerance:
            continue
        sign = 1 if e * (1 if step > 0 else -1) > 0 else -1
        if last_sign and sign != last_sign:
            oscillations += 1
        last_sign = sign

    return StepMetrics(
        rise_time_ms=rise,
        overshoot_pct=overshoot,
        peak_deg=response.positions_deg[peak_i],
        peak_time_ms=times[peak_i] if overshoot > 0 else None,
        settling_time_ms=settling,
        steady_state_error_deg=steady,
        oscillations=oscillations,
        tolerance_deg=tolerance,
    )
