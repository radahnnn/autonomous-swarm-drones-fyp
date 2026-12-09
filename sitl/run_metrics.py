"""Live run metrics and an end-of-run pass/fail report (pure logic, no I/O except report writing).

Fed with the agents' latest status messages. Separation is computed from the 1 Hz status positions,
so it is a *sampled* value: it can miss a dip between two samples and must never be described as a
continuous-time guarantee. The gate defaults to horizontal distance (the project's acceptance
definition); the 3-D gap is reported next to it because altitude layering only helps the latter.
"""
from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple

import numpy as np

from sitl.separation_geometry import horizontal_equivalent_gap

GATE_M = 2.5


class RunMetrics:
    def __init__(self, count: int, gate_m: float = GATE_M, warn_margin_m: float = 0.25,
                 history_s: float = 300.0, sample_period_s: float = 0.5,
                 gate_metric: str = "horizontal", max_status_age_s: float = 3.0,
                 vertical_radius_m: Optional[float] = None):
        if gate_metric not in ("horizontal", "3d", "ellipsoid"):
            raise ValueError("gate_metric must be 'horizontal', '3d' or 'ellipsoid'")
        if gate_metric == "ellipsoid" and not (vertical_radius_m and math.isfinite(vertical_radius_m) and vertical_radius_m > 0):
            raise ValueError("the ellipsoid gate needs a positive vertical radius")
        self.vertical_radius_m = vertical_radius_m
        self.count, self.gate_m, self.warn_margin_m = count, float(gate_m), float(warn_margin_m)
        self.gate_metric, self.max_status_age_s = gate_metric, max_status_age_s
        self.sample_period_s = sample_period_s
        self.history: Deque[Tuple[float, float]] = deque(maxlen=max(10, int(history_s / sample_period_s)))
        self.started_at: Optional[float] = None
        self.last_sample_at = -math.inf
        self.samples = 0
        self.min_gap_m = math.inf
        self.min_gap_3d_m = math.inf
        self.min_gap_at: Optional[float] = None
        self.gaps: List[float] = []
        self.violations = 0
        self.violation_time_s = 0.0
        self.warnings = 0
        self._state = "n/a"
        self._last_t: Optional[float] = None
        self.current: Dict[str, Any] = {"gap_m": None, "gap_horizontal_m": None, "gap_3d_m": None, "pair": None}
        self.drones: List[Dict[str, Any]] = []
        self.tracking_errors: List[float] = []
        self.max_link_age_s = 0.0
        self.counters: Dict[str, int] = {}
        self.event_log: List[Dict[str, Any]] = []
        self.max_alt: Dict[int, float] = {}
        # Evidence completeness (Codex review #5) and simulator ground truth (#16).
        self.ever_airborne: set = set()
        self.complete_samples = 0
        self.completeness_samples = 0
        self.missing_airborne_episodes = 0
        self._missing: Dict[int, bool] = {}
        self.stale_position_samples = 0
        self.true_min_gap_m = math.inf
        self.true_min_horizontal_m = math.inf
        self.true_min_3d_m = math.inf
        self.true_samples = 0
        self.true_3d_samples = 0
        self.true_violations = 0
        self._true_violating = False
        self.ground_contacts = 0
        self._low: Dict[int, bool] = {}

    # ------------------------------------------------------------------ input
    def note_event(self, kind: str, now: float, **data: Any) -> None:
        self.counters[kind] = self.counters.get(kind, 0) + 1
        if len(self.event_log) < 500:
            self.event_log.append({"t": round(now - (self.started_at or now), 2), "kind": kind, **data})

    def update(self, now: float, statuses: Dict[int, Dict[str, Any]]) -> None:
        if self.started_at is None:
            self.started_at = now
        if now - self.last_sample_at < self.sample_period_s:
            return
        self.last_sample_at = now
        points: Dict[int, np.ndarray] = {}
        truths: Dict[int, np.ndarray] = {}
        drones: List[Dict[str, Any]] = []
        for index in range(self.count):
            status = statuses.get(index)
            info: Dict[str, Any] = {"id": index + 1, "mode": None, "link_age_s": None,
                                    "tracking_error_m": None, "airborne": False,
                                    "coordinator_connected": None}
            if status:
                received = status.get("operator_received_at", status.get("timestamp"))
                try:
                    age = now - float(received)
                except (TypeError, ValueError):
                    age = None
                info["link_age_s"] = None if age is None else round(age, 2)
                info["mode"] = (status.get("mode_switch") or {}).get("mode") or status.get("control_mode")
                info["coordinator_connected"] = status.get("coordinator_connected")
                info["airborne"] = bool(status.get("airborne"))
                position = status.get("position")
                fresh = age is not None and 0.0 <= age <= self.max_status_age_s
                if fresh:
                    self.max_link_age_s = max(self.max_link_age_s, age)
                position_age = status.get("position_age_s")
                position_fresh = (position_age is None or
                                  (isinstance(position_age, (int, float)) and 0.0 <= position_age <= self.MAX_POSITION_AGE_S))
                if fresh and not position_fresh and info["airborne"]:
                    self.stale_position_samples += 1        # a fresh status carrying an old vehicle position
                if (fresh and position_fresh and isinstance(position, (list, tuple)) and len(position) == 3 and
                        all(isinstance(v, (int, float)) and math.isfinite(v) for v in position)):
                    self._check_ground_contact(index, status, -float(position[2]), now)
                    if info["airborne"]:
                        points[index] = np.asarray(position, dtype=float)
                        truth = status.get("true_position_ne")
                        if (isinstance(truth, (list, tuple)) and len(truth) == 2 and
                                all(isinstance(v, (int, float)) and math.isfinite(v) for v in truth)):
                            altitude = status.get("true_altitude_m")
                            truths[index] = np.asarray(
                                [*truth, float(altitude)] if isinstance(altitude, (int, float)) and math.isfinite(altitude)
                                else truth, dtype=float)
                    target = status.get("position_target_ne")
                    if (info["airborne"] and isinstance(target, (list, tuple)) and len(target) == 2):
                        try:
                            error = float(np.linalg.norm(np.asarray(position[:2]) - np.asarray(target, dtype=float)))
                            if math.isfinite(error):
                                info["tracking_error_m"] = round(error, 2)
                                self.tracking_errors.append(error)
                        except (TypeError, ValueError):
                            pass
            drones.append(info)
        self.drones = drones
        self._track_completeness(points, statuses)
        self._track_truth(truths, now)
        gap = gap3d = gap_shape = None
        pair_h = pair_3d = pair_shape = None
        ids = sorted(points)
        for a in range(len(ids)):
            for b in range(a + 1, len(ids)):
                delta = points[ids[a]] - points[ids[b]]
                horizontal = float(np.linalg.norm(delta[:2]))
                spatial = float(np.linalg.norm(delta))
                pair = (ids[a] + 1, ids[b] + 1)
                if gap is None or horizontal < gap:
                    gap, pair_h = horizontal, pair
                if gap3d is None or spatial < gap3d:
                    gap3d, pair_3d = spatial, pair
                if self.gate_metric == "ellipsoid":
                    shaped = horizontal_equivalent_gap(horizontal, abs(float(delta[2])), self.gate_m, self.vertical_radius_m)
                    if gap_shape is None or shaped < gap_shape:
                        gap_shape, pair_shape = shaped, pair
        if gap is None:
            self.current = {"gap_m": None, "gap_horizontal_m": None, "gap_3d_m": None, "pair": None}
            self._state, self._last_t = "n/a", now
            return
        if self.gate_metric == "horizontal":
            measured, pair_measured = gap, pair_h
        elif self.gate_metric == "3d":
            measured, pair_measured = gap3d, pair_3d
        else:
            measured, pair_measured = gap_shape, pair_shape
        self.current = {"gap_m": measured, "gap_horizontal_m": gap, "gap_3d_m": gap3d, "pair": pair_measured}
        self.samples += 1
        self.gaps.append(measured)
        self.history.append((now - self.started_at, measured))
        if measured < self.min_gap_m:
            self.min_gap_m, self.min_gap_at = measured, now - self.started_at
        if gap3d is not None:
            self.min_gap_3d_m = min(self.min_gap_3d_m, gap3d)
        state = ("violation" if measured < self.gate_m else
                 "warn" if measured < self.gate_m + self.warn_margin_m else "ok")
        if state == "violation":
            if self._state != "violation":
                self.violations += 1
            elif self._last_t is not None:
                self.violation_time_s += max(0.0, now - self._last_t)   # only between violating samples
        elif state == "warn" and self._state not in ("warn", "violation"):
            self.warnings += 1
        self._state, self._last_t = state, now

    MAX_POSITION_AGE_S = 1.0
    LAND_MODE = 9

    def _track_completeness(self, points: Dict[int, np.ndarray], statuses: Dict[int, Dict[str, Any]]) -> None:
        """A drone that has flown and is now absent from the airborne set without having landed (status says
        airborne-but-stale, or nothing at all) is a hole in the evidence: its separation is unknown, not fine."""
        self.ever_airborne |= set(points)
        if not self.ever_airborne:
            return
        all_present = True
        self.completeness_samples += 1
        for index in self.ever_airborne:
            status = statuses.get(index) or {}
            # Present = we have a fresh airborne position, or a status that says it is no longer airborne (landing or
            # landed; landing drones are still armed). Missing = no usable status while it may still be flying.
            not_flying = bool(status) and status.get("airborne") is False
            missing = index not in points and not not_flying
            if missing and not self._missing.get(index):
                self.missing_airborne_episodes += 1
            self._missing[index] = missing
            all_present = all_present and not missing
        if all_present:
            self.complete_samples += 1

    def _track_truth(self, truths: Dict[int, np.ndarray], now: float) -> None:
        """True (simulator) separation, judged with the run's gate metric when true altitudes are available (altitude
        layers only count if the truth shows them); horizontal and 3-D true minima are kept without crashing on mixed
        2-D/3-D truth vectors."""
        ids = sorted(truths)
        if len(ids) < 2:
            return
        gap, horizontal_gap = math.inf, math.inf
        all_have_3d = all(len(truths[i]) == 3 for i in ids)
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                pa, pb = truths[a], truths[b]
                horizontal = float(np.linalg.norm(pa[:2] - pb[:2]))
                horizontal_gap = min(horizontal_gap, horizontal)
                vertical = abs(float(pa[2] - pb[2])) if (len(pa) == 3 and len(pb) == 3) else None
                if vertical is not None:
                    self.true_min_3d_m = min(self.true_min_3d_m, math.hypot(horizontal, vertical))
                if vertical is None or self.gate_metric == "horizontal":
                    measured = horizontal
                elif self.gate_metric == "3d":
                    measured = math.hypot(horizontal, vertical)
                else:
                    measured = horizontal_equivalent_gap(horizontal, vertical, self.gate_m, self.vertical_radius_m)
                gap = min(gap, measured)
        self.true_samples += 1
        if all_have_3d:
            self.true_3d_samples += 1
        self.true_min_gap_m = min(self.true_min_gap_m, gap)
        self.true_min_horizontal_m = min(self.true_min_horizontal_m, horizontal_gap)
        violating = gap < self.gate_m
        if violating and not self._true_violating:
            self.true_violations += 1
        self._true_violating = violating


    def _check_ground_contact(self, index: int, status: Dict[str, Any], altitude: float, now: float) -> None:
        """An armed drone that has flown (> 2 m) and is back near the ground (< 0.5 m) while NOT in LAND mode hit the
        ground or lost height: the run is not a clean flight even if separation was fine. (Found live: a battery-sag
        model made every drone sink and bounce while four runs still reported PASS.)"""
        if not status.get("armed"):
            self._low[index] = False
            return
        self.max_alt[index] = max(self.max_alt.get(index, 0.0), altitude)
        low = (self.max_alt[index] > 2.0 and altitude < 0.5 and status.get("vehicle_mode") != self.LAND_MODE)
        if low and not self._low.get(index):
            self.ground_contacts += 1
            self.note_event("ground_contact_while_armed", now, drone=index + 1, altitude_m=round(altitude, 2))
        self._low[index] = low

    # ----------------------------------------------------------------- output
    def snapshot(self, max_points: int = 120) -> Dict[str, Any]:
        history = list(self.history)
        if len(history) > max_points:
            step = len(history) / max_points
            history = [history[int(i * step)] for i in range(max_points)]
        gap = self.current["gap_m"]
        gap_h = self.current.get("gap_horizontal_m")
        return {
            "gate_m": self.gate_m, "gate_metric": self.gate_metric, "vertical_radius_m": self.vertical_radius_m,
            "state": self._state,
            "gap_m": None if gap is None else round(gap, 2),
            "gap_horizontal_m": None if gap_h is None else round(gap_h, 2),
            "gap_3d_m": None if self.current["gap_3d_m"] is None else round(self.current["gap_3d_m"], 2),
            "margin_m": None if gap is None else round(gap - self.gate_m, 2),
            "pair": self.current["pair"],
            "min_gap_m": None if not math.isfinite(self.min_gap_m) else round(self.min_gap_m, 2),
            "violations": self.violations, "violation_time_s": round(self.violation_time_s, 1),
            "warnings": self.warnings, "samples": self.samples,
            "history": [[round(t, 1), round(g, 2)] for t, g in history],
            "drones": self.drones, "counters": dict(self.counters),
            "max_link_age_s": round(self.max_link_age_s, 2),
        }

    def report(self, ended_at: Optional[float] = None) -> Dict[str, Any]:
        gaps = np.asarray(self.gaps, dtype=float)
        duration = None if self.started_at is None or ended_at is None else round(ended_at - self.started_at, 1)
        has_data = self.samples > 0
        failed = self.violations > 0 or self.ground_contacts > 0 or self.true_violations > 0
        coverage = (self.complete_samples / self.completeness_samples) if self.completeness_samples else 0.0
        has_3d_truth = (self.gate_metric == "horizontal" or self.true_samples == 0
                        or self.true_3d_samples >= self.true_samples)
        complete = has_data and coverage >= 0.95 and self.missing_airborne_episodes == 0 and has_3d_truth
        passed = bool(has_data and not failed and complete)
        tracking = np.asarray(self.tracking_errors, dtype=float)
        return {
            # FAIL beats INCOMPLETE beats PASS: missing safety evidence is not a pass (Codex review #5).
            "result": ("NO DATA" if not has_data else "FAIL" if failed else "PASS" if passed else "INCOMPLETE"),
            "evidence_coverage": round(coverage, 3),
            "drones_observed_airborne": len(self.ever_airborne),
            "missing_airborne_episodes": self.missing_airborne_episodes,
            "stale_position_samples": self.stale_position_samples,
            "true_min_gap_m": None if not math.isfinite(self.true_min_gap_m) else round(self.true_min_gap_m, 3),
            "true_min_horizontal_gap_m": (None if not math.isfinite(self.true_min_horizontal_m)
                                          else round(self.true_min_horizontal_m, 3)),
            "true_min_3d_gap_m": (None if not math.isfinite(self.true_min_3d_m)
                                  else round(self.true_min_3d_m, 3)),
            "true_violation_episodes": self.true_violations, "true_samples": self.true_samples,
            "true_3d_samples": self.true_3d_samples,
            "gate_m": self.gate_m, "gate_metric": self.gate_metric, "vertical_radius_m": self.vertical_radius_m,
            "sampled_note": "separation is sampled from ~1 Hz status positions, not continuous",
            "duration_s": duration, "drones": self.count, "airborne_pair_samples": self.samples,
            "min_gap_m": None if not has_data else round(float(gaps.min()), 3),
            "min_gap_at_s": None if self.min_gap_at is None else round(self.min_gap_at, 1),
            "min_gap_3d_m": None if not math.isfinite(self.min_gap_3d_m) else round(self.min_gap_3d_m, 3),
            "p05_gap_m": None if not has_data else round(float(np.percentile(gaps, 5)), 3),
            "ground_contacts_while_armed": self.ground_contacts,
            "violation_episodes": self.violations, "violation_time_s": round(self.violation_time_s, 1),
            "warning_episodes": self.warnings, "warn_margin_m": self.warn_margin_m,
            "mean_tracking_error_m": None if tracking.size == 0 else round(float(tracking.mean()), 3),
            "p95_tracking_error_m": None if tracking.size == 0 else round(float(np.percentile(tracking, 95)), 3),
            "max_status_age_s": round(self.max_link_age_s, 2),
            "counters": dict(self.counters), "events": list(self.event_log),
        }

    def report_markdown(self, ended_at: Optional[float] = None) -> str:
        r = self.report(ended_at)
        radius_note = f", vertical radius {r['vertical_radius_m']} m" if r["gate_metric"] == "ellipsoid" else ""
        lines = [f"# Run report — {r['result']}", "",
                 f"- Gate: {r['gate_m']} m ({r['gate_metric']} separation{radius_note}, **sampled**)",
                 f"- Duration: {r['duration_s']} s, drones: {r['drones']}",
                 f"- Minimum gap: {r['min_gap_m']} m at t={r['min_gap_at_s']} s (3-D minimum {r['min_gap_3d_m']} m, 5th percentile {r['p05_gap_m']} m)",
                 f"- True (simulator) minimum gap: {r['true_min_gap_m']} m ({r['gate_metric']}) | horizontal {r['true_min_horizontal_gap_m']} m | 3-D {r['true_min_3d_gap_m']} m over {r['true_samples']} samples ({r['true_3d_samples']} 3-D); true violation episodes: {r['true_violation_episodes']}",
                 f"- Evidence: coverage {r['evidence_coverage']}, airborne drones observed {r['drones_observed_airborne']}/{r['drones']}, drones missing while airborne: {r['missing_airborne_episodes']}, stale-position samples: {r['stale_position_samples']}",
                 f"- Violation episodes: {r['violation_episodes']} ({r['violation_time_s']} s); warning episodes (< gate + {r['warn_margin_m']} m): {r['warning_episodes']}",
                 f"- Tracking error: mean {r['mean_tracking_error_m']} m, p95 {r['p95_tracking_error_m']} m",
                 f"- Oldest status seen: {r['max_status_age_s']} s",
                 f"- Events: {r['counters'] or 'none'}", ""]
        if r["events"]:
            lines += ["## Event log", ""] + [f"- t={e['t']} s `{e['kind']}`" for e in r["events"][:60]]
        return "\n".join(lines) + "\n"

    def write_report(self, directory: Path, ended_at: Optional[float] = None) -> Tuple[Path, Path]:
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        json_path, md_path = directory / "run_report.json", directory / "RUN_REPORT.md"
        json_path.write_text(json.dumps(self.report(ended_at), indent=2) + "\n")
        md_path.write_text(self.report_markdown(ended_at))
        return json_path, md_path
