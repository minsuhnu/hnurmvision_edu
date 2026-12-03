"""Exact offline reproduction of the runtime rotation-model aim path on recorded sessions.

The real C++ RotationEstimator is replayed separately (replay_rotation_env.cpp) on the
exact observation stream; this module re-implements only the *downstream* selection logic
from src/lesson04_runtime.cpp / lessons/lesson05_aiming.cpp:

  * latch of the last valid estimate (rotation_model.latch_ms),
  * aim_slot hysteresis (aim_slot_hysteresis, evaluated at now + 0.22 s),
  * lesson05 hit point: best facing slot at (now - anchor_t) + image_age + lead + flight,
    with the preferred-slot override.

It is used by the offline A/B and attribution scripts to score a candidate estimator
against ground truth / the recorded commands; it is not linked into the online path.
"""
import bisect
import csv
import math

import numpy as np

NUMERIC_FIELDS = ("obs", "t", "valid", "omega", "radius", "phase", "anchor_t",
                  "phase_residual", "lateral_residual", "samples", "slots", "size",
                  "last_slot", "cx", "cy", "cz", "los_x", "los_y", "lat_x", "lat_y",
                  "h0", "h1", "h2", "h3")


def load_replay_csv(path):
    """Load replay_rotation_env output as typed dicts (reason stays str)."""
    rows = []
    with open(path) as fh:
        for row in csv.DictReader(fh):
            typed = {}
            for key, value in row.items():
                if key in NUMERIC_FIELDS:
                    typed[key] = int(value) if key in ("obs", "valid", "samples", "slots",
                                                       "size", "last_slot") else float(value)
                else:
                    typed[key] = value.strip()
            rows.append(typed)
    return rows


class RotationState:
    __slots__ = ("estimate",)

    def __init__(self, estimate):
        self.estimate = estimate


def _phase(est, dt, slot):
    return est["phase"] + est["omega"] * dt + slot * math.pi / 2.0


def slot_center(est, dt, slot):
    ph = _phase(est, dt, slot)
    los = np.array([est["los_x"], est["los_y"], 0.0])
    lat = np.array([est["lat_x"], est["lat_y"], 0.0])
    offset = -math.cos(ph) * los + math.sin(ph) * lat
    offset[2] = 0.0
    center = np.array([est["cx"], est["cy"], est["cz"]]) + est["radius"] * offset
    center[2] += est["h%d" % slot]
    return center


def slot_normal(est, dt, slot):
    ph = _phase(est, dt, slot)
    los = np.array([est["los_x"], est["los_y"], 0.0])
    lat = np.array([est["lat_x"], est["lat_y"], 0.0])
    normal = -math.cos(ph) * los + math.sin(ph) * lat
    normal[2] = 0.0
    return normal


def facing(est, dt, slot, origin=np.zeros(3)):
    center = slot_center(est, dt, slot) - origin
    norm = np.linalg.norm(center)
    if not (norm > 1e-6):
        return -1.0
    return float(slot_normal(est, dt, slot) @ (-center / norm))


def best_slot(est, dt, origin=np.zeros(3)):
    best, best_facing = 0, -2.0
    for slot in range(4):
        value = facing(est, dt, slot, origin)
        if value > best_facing:
            best, best_facing = slot, value
    return best, best_facing


def aim_point(est, preferred_slot, from_anchor, origin=np.zeros(3)):
    """Port of the rotation branch of lesson05_aiming (preferred slot + hysteresis)."""
    best, best_facing = best_slot(est, from_anchor, origin)
    slot, value = best, best_facing
    if preferred_slot is not None and 0 <= preferred_slot < 4:
        preferred = facing(est, from_anchor, preferred_slot, origin)
        if preferred > best_facing - 0.10:
            slot, value = preferred_slot, preferred
    return slot_center(est, from_anchor, slot), value, slot


class RuntimeAimEmulator:
    """Feed processed frames in order; then query the effective aim state per frame.

    frames: list of dicts with at least {"capture_t", "t", "fed_observation"} plus the
    replay estimate for observation frames, passed separately as {capture_t: estimate}
    (the C++ estimator state after that observation, carrying its own validity).

    semantics mirrored from update_lightbar_track(): the estimate is only *used* on frames
    that produced a fresh accepted observation; invalid estimates latch the last valid one
    for rotation_model.latch_ms, otherwise rotation becomes invalid and aim_slot resets.
    """

    def __init__(self, frames, estimates, latch_s, nominal_lead_s=0.22, hysteresis=0.10):
        self.frames = frames
        self.estimates = estimates  # capture_t -> replay row dict
        self.latch_s = latch_s
        self.nominal_lead_s = nominal_lead_s
        self.hysteresis = hysteresis
        self.current = [None] * len(frames)  # effective RotationEstimate or None
        self.preferred = [None] * len(frames)
        self._run()

    def _run(self):
        last_valid = None
        last_anchor = -1e9
        preferred = None
        for index, frame in enumerate(self.frames):
            state = self.current[index - 1] if index else None
            pref = self.preferred[index - 1] if index else None
            if frame.get("fed_observation"):
                estimate = self.estimates.get(round(frame["capture_t"], 6))
                if estimate is None:
                    estimate = self.estimates.get(frame["capture_t"])
                if estimate is not None and str(estimate.get("valid", "0")).strip() in ("1", "1.0"):
                    last_valid = estimate
                    last_anchor = estimate["anchor_t"]
                    state = estimate
                elif last_valid is not None and frame["capture_t"] - last_anchor <= self.latch_s:
                    state = last_valid
                else:
                    last_valid = None
                    state = None
                    preferred = None
            if state is not None:
                previous = pref
                now_dt = frame["capture_t"] - state["anchor_t"] + self.nominal_lead_s
                best, best_facing = best_slot(state, now_dt)
                previous_facing = facing(state, now_dt, previous) if previous is not None else -2.0
                if previous is not None and previous_facing > best_facing - self.hysteresis:
                    pref = previous
                else:
                    pref = best
            self.current[index] = state
            self.preferred[index] = pref

    def state_at(self, index):
        return self.current[index], self.preferred[index]

    def last_observation_index(self, index):
        while index >= 0 and not self.frames[index].get("fed_observation"):
            index -= 1
        return index
