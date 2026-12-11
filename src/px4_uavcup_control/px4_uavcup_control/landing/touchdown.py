"""Touchdown evidence for the post-latch visual final descent.

PX4 v1.17 ``MulticopterLandDetector`` reports ``ground_contact`` in a
climb-rate-controlled mode only while the trajectory velocity setpoint is at
least ``1.1 * LNDMC_Z_VEL_MAX`` (0.275 m/s with the default 0.25 m/s), or
when thrust has fallen below its low-throttle threshold. The final descent
commands 0.05 m/s (SITL and Pi profiles), so PX4 cannot report contact while it remains in
Offboard. This module decides when the vehicle has *stopped following* the
commanded descent for long enough to hand off to PX4 Land.

The result only permits a PX4 Land request. PX4 Land then runs PX4's own
land detector, and disarm still requires PX4 ``landed=true``. No single
sample, marker range or zero vertical velocity can confirm touchdown.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TouchdownConfig:
    """Thresholds for stalled-descent touchdown evidence."""

    # Measured-progress window and how long all conditions must persist.
    window_s: float = 1.5
    confirm_s: float = 1.0
    # Do not evaluate contact immediately after the XY/yaw latch.
    min_elapsed_s: float = 2.0
    # Contact means progress over the window is at most this fraction of the
    # commanded descent over the same window.
    stall_ratio: float = 0.25
    # Same order as PX4's LNDMC_Z_VEL_MAX / LNDMC_XY_VEL_MAX intent.
    max_vertical_speed_m_s: float = 0.25
    max_horizontal_speed_m_s: float = 0.30
    # Required measured descent since latch before contact is plausible:
    # max(min_progress_m, min_progress_ratio * expected clearance at latch).
    min_progress_m: float = 0.03
    min_progress_ratio: float = 0.5
    # A command below this fraction of nominal does not count as descent.
    min_command_ratio: float = 0.8
    # Local-position gaps longer than this restart the window.
    max_sample_gap_s: float = 0.3
    # Veto only: a fresh marker estimate showing more gripper clearance than
    # this means the vehicle is still airborne. A small or missing marker
    # range never confirms contact by itself.
    marker_veto_clearance_m: float = 0.08

    def validate(self) -> None:
        positive = {
            'window_s': self.window_s,
            'confirm_s': self.confirm_s,
            'max_vertical_speed_m_s': self.max_vertical_speed_m_s,
            'max_horizontal_speed_m_s': self.max_horizontal_speed_m_s,
            'max_sample_gap_s': self.max_sample_gap_s,
            'marker_veto_clearance_m': self.marker_veto_clearance_m,
        }
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'touchdown {name} must be finite and positive')
        bounded = {
            'stall_ratio': self.stall_ratio,
            'min_progress_ratio': self.min_progress_ratio,
            'min_command_ratio': self.min_command_ratio,
        }
        for name, value in bounded.items():
            if not math.isfinite(value) or not 0.0 < value < 1.0:
                raise ValueError(f'touchdown {name} must be in (0, 1)')
        for name, value in (('min_elapsed_s', self.min_elapsed_s),
                            ('min_progress_m', self.min_progress_m)):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f'touchdown {name} must be non-negative')
        if self.max_sample_gap_s >= self.window_s:
            raise ValueError('touchdown sample gap must be shorter than window')


@dataclass(frozen=True)
class TouchdownEvidence:
    candidate: bool
    confirmed: bool
    reason: str
    progress_m: float = float('nan')
    window_progress_m: float = float('nan')


class TouchdownDetector:
    """Stateful stalled-descent detector fed with PX4 local-position samples.

    Times are seconds on one monotonic clock (PX4 sample time in the node).
    ``z_ned`` is positive down, so downward progress is ``z - start_z``.
    """

    def __init__(self, config: TouchdownConfig | None = None) -> None:
        self.config = config or TouchdownConfig()
        self.config.validate()
        self._active = False
        self._samples: deque = deque()
        self._start_t = None
        self._start_z = None
        self._required_progress = self.config.min_progress_m
        self._nominal_speed = 0.0
        self._candidate_since = None
        self._last_t = None
        self.last = TouchdownEvidence(False, False, 'inactive')

    @property
    def active(self) -> bool:
        return self._active

    def reset(self) -> None:
        self._active = False
        self._samples.clear()
        self._start_t = None
        self._start_z = None
        self._candidate_since = None
        self._last_t = None
        self.last = TouchdownEvidence(False, False, 'inactive')

    def start(self, expected_clearance_m: float,
              nominal_descent_m_s: float) -> None:
        """Arm the detector at the XY/yaw latch of the final descent."""
        if (not math.isfinite(nominal_descent_m_s)
                or nominal_descent_m_s <= 0.0):
            raise ValueError('nominal descent speed must be positive')
        if not math.isfinite(expected_clearance_m) or expected_clearance_m < 0:
            expected_clearance_m = 0.0
        self.reset()
        self._active = True
        self._nominal_speed = float(nominal_descent_m_s)
        self._required_progress = max(
            self.config.min_progress_m,
            self.config.min_progress_ratio * float(expected_clearance_m))
        self.last = TouchdownEvidence(False, False, 'waiting_for_sample')

    def _hold(self, reason: str, keep_window: bool = True,
              progress: float = float('nan'),
              window_progress: float = float('nan')) -> TouchdownEvidence:
        self._candidate_since = None
        if not keep_window:
            self._samples.clear()
        self.last = TouchdownEvidence(
            False, False, reason, progress, window_progress)
        return self.last

    def update(self, t_s: float, z_ned: float, vz_ned: float,
               vx_ned: float, vy_ned: float, velocity_valid: bool,
               commanded_down_m_s: float,
               marker_clearance_m: float = float('nan')) -> TouchdownEvidence:
        """Add one local-position sample and return the current evidence.

        ``marker_clearance_m`` is the gripper clearance from a *fresh* marker
        pose, or NaN when none is available. It can only veto contact.
        """
        cfg = self.config
        if not self._active:
            self.last = TouchdownEvidence(False, False, 'inactive')
            return self.last
        if not math.isfinite(t_s):
            return self._hold('invalid_time', keep_window=False)
        if self._last_t is not None and t_s <= self._last_t:
            # Duplicate or reordered PX4 sample: ignore it without resetting.
            return self.last
        gap = None if self._last_t is None else t_s - self._last_t
        self._last_t = t_s
        values = (z_ned, vz_ned, vx_ned, vy_ned, commanded_down_m_s)
        if not velocity_valid or not all(math.isfinite(v) for v in values):
            return self._hold('invalid_sample', keep_window=False)
        if self._start_t is None:
            self._start_t = t_s
            self._start_z = z_ned
        if gap is not None and gap > cfg.max_sample_gap_s:
            self._samples.clear()
            self._samples.append((t_s, z_ned, vz_ned, vx_ned, vy_ned))
            return self._hold('sample_gap')
        if commanded_down_m_s < cfg.min_command_ratio * self._nominal_speed:
            return self._hold('no_descent_command', keep_window=False)

        self._samples.append((t_s, z_ned, vz_ned, vx_ned, vy_ned))
        while (len(self._samples) > 1
               and t_s - self._samples[1][0] >= cfg.window_s):
            self._samples.popleft()

        progress = z_ned - self._start_z
        if t_s - self._start_t < cfg.min_elapsed_s:
            return self._hold('too_early', progress=progress)
        span = t_s - self._samples[0][0]
        if span < cfg.window_s:
            return self._hold('filling_window', progress=progress)
        window_progress = z_ned - self._samples[0][1]
        if progress < self._required_progress:
            return self._hold('insufficient_descent', progress=progress,
                              window_progress=window_progress)
        if window_progress > cfg.stall_ratio * commanded_down_m_s * span:
            return self._hold('descending', progress=progress,
                              window_progress=window_progress)
        if any(abs(s[2]) > cfg.max_vertical_speed_m_s for s in self._samples):
            return self._hold('vertical_motion', progress=progress,
                              window_progress=window_progress)
        if any(math.hypot(s[3], s[4]) > cfg.max_horizontal_speed_m_s
               for s in self._samples):
            return self._hold('horizontal_motion', progress=progress,
                              window_progress=window_progress)
        if (math.isfinite(marker_clearance_m)
                and marker_clearance_m > cfg.marker_veto_clearance_m):
            return self._hold('marker_shows_clearance', progress=progress,
                              window_progress=window_progress)

        if self._candidate_since is None:
            self._candidate_since = t_s
        confirmed = t_s - self._candidate_since >= cfg.confirm_s
        self.last = TouchdownEvidence(
            True, confirmed, 'contact_confirmed' if confirmed else
            'contact_candidate', progress, window_progress)
        return self.last
