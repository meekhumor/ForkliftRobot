"""
ArUco-based pallet alignment controller (pure logic, no I/O).

Feed it the ArUco detections from the camera each tick; it returns the left/right
wheel PWM to send to the ESP32 (/drive?l=..&r=..), plus a state and message.

Used by:
  - dashboard/app.py          (Pallet Alignment panel on the dashboard)
  - camera/aruco_align_test.py (standalone test script)

Strategy (skid-steer, camera looking forward along the forks):
  1. ROTATING    - turn in place until the marker is centred (|bearing| small)
  2. APPROACHING - drive forward, steering to keep the marker centred,
                   slowing down as the target distance gets close
  3. BACKING     - reverse straight if we overshot (closer than target)
  4. DONE        - within distance tolerance and centred for a few frames
  SEARCHING / FAILED - marker lost: stop immediately, give up after a timeout

Sign convention (from ArucoMarkerDetector): bearing_deg > 0 means the marker is
to the RIGHT in the displayed (flip-corrected) view; turning right = l>0, r<0.
"""

from dataclasses import dataclass, asdict
from typing import Optional
import time


@dataclass
class AlignConfig:
    target_cm: float = 20.0          # desired forward distance from camera to marker
    dist_tol_cm: float = 2.0         # +/- band counted as "at distance"
    bearing_tol_deg: float = 3.0     # centred when |bearing| below this
    bearing_realign_deg: float = 8.0 # while approaching, stop and re-rotate above this
    marker_id: Optional[int] = None  # None = nearest marker
    max_speed: int = 110             # PWM cap for driving forward/back
    min_speed: int = 70              # lowest PWM that still moves the robot
    turn_max: int = 100              # PWM cap for rotating in place
    turn_min: int = 70               # lowest PWM that still rotates the robot
    kp_dist: float = 3.0             # PWM per cm of distance error
    kp_turn: float = 4.0             # PWM per degree when rotating in place
    kp_steer: float = 1.5            # PWM per degree of steering while driving
    lost_hold_s: float = 0.3         # keep last command through short detection dropouts
    lost_abort_s: float = 5.0        # give up if no marker for this long
    done_frames: int = 3             # consecutive in-tolerance updates to finish
    timeout_s: float = 60.0          # overall time limit

    @classmethod
    def from_dict(cls, data: dict) -> "AlignConfig":
        cfg = cls()
        for key, val in (data or {}).items():
            if not hasattr(cfg, key) or val is None or val == "":
                continue
            default = getattr(cls, key, None)
            if key == "marker_id":
                cfg.marker_id = int(val)
            elif isinstance(default, int) and not isinstance(default, bool):
                setattr(cfg, key, int(float(val)))
            elif isinstance(default, float):
                setattr(cfg, key, float(val))
        cfg.validate()
        return cfg

    def validate(self):
        if not (3 <= self.target_cm <= 300):
            raise ValueError("target_cm must be between 3 and 300")
        for name in ("max_speed", "min_speed", "turn_max", "turn_min"):
            if not (0 <= getattr(self, name) <= 255):
                raise ValueError(f"{name} must be 0..255")
        if self.min_speed > self.max_speed:
            raise ValueError("min_speed must be <= max_speed")
        if self.turn_min > self.turn_max:
            raise ValueError("turn_min must be <= turn_max")


TERMINAL_STATES = ("DONE", "FAILED", "STOPPED")


@dataclass
class AlignCommand:
    left: int
    right: int
    state: str
    message: str
    target: Optional[dict] = None
    elapsed_s: float = 0.0

    def to_dict(self):
        return asdict(self)


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _scaled(err_abs, gain, lo, hi):
    """Proportional magnitude, but never below the motor's minimum moving PWM."""
    return int(round(_clamp(err_abs * gain, lo, hi)))


class PalletAligner:
    def __init__(self, config: AlignConfig):
        self.cfg = config
        self.state = "ROTATING"
        self.start_time = None
        self.last_seen = None
        self.last_cmd = (0, 0)
        self.done_count = 0

    @property
    def finished(self):
        return self.state in TERMINAL_STATES

    def stop(self, message="Stopped by user"):
        self.state = "STOPPED"
        return AlignCommand(0, 0, self.state, message)

    def _pick(self, detections):
        usable = [d for d in detections or [] if d.get("forward_cm") is not None and d.get("bearing_deg") is not None]
        if self.cfg.marker_id is not None:
            usable = [d for d in usable if d.get("id") == self.cfg.marker_id]
        if not usable:
            return None
        return min(usable, key=lambda d: d["forward_cm"])

    def update(self, detections, now=None) -> AlignCommand:
        now = time.time() if now is None else now
        if self.start_time is None:
            self.start_time = now
            self.last_seen = now
        elapsed = now - self.start_time

        def cmd(l, r, msg, target=None):
            self.last_cmd = (int(l), int(r))
            return AlignCommand(int(l), int(r), self.state, msg, target, round(elapsed, 2))

        if self.finished:
            return cmd(0, 0, "Finished")

        if elapsed > self.cfg.timeout_s:
            self.state = "FAILED"
            return cmd(0, 0, f"Timed out after {self.cfg.timeout_s:.0f}s")

        target = self._pick(detections)
        want = f"marker #{self.cfg.marker_id}" if self.cfg.marker_id is not None else "a marker"

        # ---- marker not visible: hold briefly, then stop, then give up
        if target is None:
            lost_for = now - self.last_seen
            if lost_for <= self.cfg.lost_hold_s and self.state != "SEARCHING":
                l, r = self.last_cmd
                return cmd(l, r, f"Marker dropout ({lost_for:.1f}s), holding")
            if lost_for > self.cfg.lost_abort_s:
                self.state = "FAILED"
                return cmd(0, 0, f"Lost {want} for {lost_for:.1f}s - aborted")
            self.state = "SEARCHING"
            self.done_count = 0
            return cmd(0, 0, f"Looking for {want}... ({lost_for:.1f}s)")

        self.last_seen = now
        info = {k: target.get(k) for k in ("id", "distance_cm", "forward_cm", "lateral_cm", "bearing_deg")}
        err = target["forward_cm"] - self.cfg.target_cm
        bearing = target["bearing_deg"]
        c = self.cfg

        # ---- finished?
        if abs(err) <= c.dist_tol_cm and abs(bearing) <= c.bearing_tol_deg:
            self.done_count += 1
            if self.done_count >= c.done_frames:
                self.state = "DONE"
                return cmd(0, 0, f"Aligned: {target['forward_cm']:.1f} cm, {bearing:+.1f}°", info)
            return cmd(0, 0, f"Settling ({self.done_count}/{c.done_frames})", info)
        self.done_count = 0

        # ---- centre the marker first (tighter threshold unless already driving)
        rotate_limit = c.bearing_realign_deg if self.state == "APPROACHING" else c.bearing_tol_deg
        if abs(bearing) > rotate_limit or abs(err) <= c.dist_tol_cm:
            self.state = "ROTATING"
            turn = _scaled(abs(bearing), c.kp_turn, c.turn_min, c.turn_max)
            turn = turn if bearing > 0 else -turn
            side = "right" if bearing > 0 else "left"
            return cmd(turn, -turn, f"Rotating {side} ({bearing:+.1f}°)", info)

        # ---- too far: drive forward with steering correction
        if err > 0:
            self.state = "APPROACHING"
            v = _scaled(err, c.kp_dist, c.min_speed, c.max_speed)
            steer = c.kp_steer * bearing
            l = _clamp(v + steer, 0, c.max_speed)
            r = _clamp(v - steer, 0, c.max_speed)
            return cmd(l, r, f"Approaching: {target['forward_cm']:.1f} → {c.target_cm:.0f} cm", info)

        # ---- too close: back straight up
        self.state = "BACKING"
        v = _scaled(-err, c.kp_dist, c.min_speed, c.max_speed)
        return cmd(-v, -v, f"Backing up: {target['forward_cm']:.1f} → {c.target_cm:.0f} cm", info)
