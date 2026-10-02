"""Summarize STM32 commissioning TTL logs without changing firmware parameters."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

MOTORS = ("FL", "FR", "RL", "RR")
RESPONSE_MAX_PERMILLE = 400
RESPONSE_ALLOWED_MASKS = (1, 2, 4, 8, 9, 6)
FIELD_COUNTS = {"D": 13, "E": 19, "C": 10, "S": 11}
LIVE_FIELD_COUNTS = {"P": 24, "R": 23, "B": 25, "W": 24, "A": 24}
RESPONSE_PHASES = {8: "pre", 9: "drive", 10: "post"}
FEEDBACK_PHASES = {11: "pre", 12: "run", 13: "post"}
SHADOW_FLAG_NAMES = (
    "chassis_fresh", "seat_fresh", "calibrated", "prediction_valid",
    "chassis_rate_low", "seat_rate_low", "rx_skew", "accel_rejected",
    "nonfinite", "output_not_off", "cal_motion", "cal_samples", "cal_stale",
)


def elapsed_ms(new: int, old: int) -> int:
    return (new - old) & 0xFFFFFFFF


def firmware_version(event: dict, major: int) -> bool:
    """Minor tuning revisions keep the trace family, not necessarily the bounds."""
    if event.get("version") == str(major):
        return True
    suffix = event.get("firmware", "").rsplit("-v", 1)
    if len(suffix) != 2:
        return False
    parts = suffix[1].split(".")
    return all(part.isdecimal() for part in parts) and int(parts[0]) == major


def guarded_pulse_policy(events: list[dict], session: int) -> dict:
    """Whitelist known revisions; never accept arbitrary log-provided limits."""
    # min/max dose, starts per 10 seconds, total reserved ON; preserve history.
    policies = {0: (20, 80, 3, 240), 1: (20, 80, 3, 240),
                2: (60, 80, 3, 240), 3: (100, 120, 2, 240),
                4: (150, 180, 2, 360)}
    revisions = set()
    invalid = False
    for event in events:
        if event['session'] != session:
            continue
        if event['type'] == '#DIAG' and 'firmware' in event and firmware_version(event, 8):
            suffix = event['firmware'].rsplit('-v', 1)
            parts = suffix[1].split('.') if len(suffix) == 2 else []
            if parts and all(part.isdecimal() for part in parts) and int(parts[0]) == 8:
                revisions.add(int(parts[1]) if len(parts) > 1 else 0)
        if event['type'] == '#WEBPD' and event.get('version') == '8' and 'revision' in event:
            if event['revision'].isdecimal():
                revisions.add(int(event['revision']))
            else:
                invalid = True
        if (event['type'] == '#WEBPD' and event.get('control') == 'PULSE_GUARDED' and
                all(key in event for key in ('min_pulse_ms', 'max_pulse_ms', 'max_starts'))):
            try:
                limits = tuple(int(event[key]) for key in ('min_pulse_ms', 'max_pulse_ms', 'max_starts'))
                maximum_on = int(event['max_on_ms']) if 'max_on_ms' in event else None
            except ValueError:
                invalid = True
                continue
            matching = [revision for revision, policy in policies.items() if policy[:3] == limits and
                        (maximum_on is None or maximum_on == policy[3])]
            if matching:
                # Rev 0/1 have identical limits; do not manufacture a conflict.
                if limits != policies[0][:3]:
                    revisions.add(matching[0])
            else:
                invalid = True
    revision = next(iter(revisions)) if len(revisions) == 1 else 0
    known = not invalid and len(revisions) <= 1 and revision in policies
    minimum, maximum, starts, maximum_on = policies.get(revision, policies[0])
    return {'revision': revision, 'identified': bool(revisions), 'known_consistent': known,
            'min_pulse_ms': minimum, 'max_pulse_ms': maximum, 'max_starts': starts,
            'max_on_ms': maximum_on}


def describe(values: list[int]) -> dict:
    if not values:
        return {"n": 0}
    return {
        "n": len(values),
        "mean": statistics.fmean(values),
        "stdev": statistics.pstdev(values),
        "min": min(values),
        "max": max(values),
    }


def summarize_bidirectional_consistency(coefficients: list[dict]) -> list[dict]:
    """Compare both signs without declaring a controller or safety validated."""
    by_key = {(c["mask"], c["pulse_ms"], c["direction"]): c for c in coefficients}
    comparisons = []
    for mask, ms in sorted({(c["mask"], c["pulse_ms"]) for c in coefficients}):
        positive, negative = by_key.get((mask, ms, 1)), by_key.get((mask, ms, -1))
        if positive is None or negative is None:
            continue
        sensors = {}
        for sensor in ("body", "seat"):
            axes = []
            for axis, name in enumerate(("roll", "pitch")):
                plus = positive["sensors"][sensor][axis]
                minus = negative["sensors"][sensor][axis]
                p = plus["deg_per_signed_duty_second"]
                n = minus["deg_per_signed_duty_second"]
                if not p["n"] or not n["n"]:
                    axes.append({"axis": name, "minimum_trials": 0,
                                 "normalized_means_same_sign": None})
                    continue
                largest = max(abs(p["mean"]), abs(n["mean"]))
                axes.append({
                    "axis": name, "minimum_trials": min(p["n"], n["n"]),
                    "positive_delta_deg": plus["post_minus_pre_deg"],
                    "negative_delta_deg": minus["post_minus_pre_deg"],
                    "normalized_means_same_sign": p["mean"] * n["mean"] > 0,
                    "all_trials_agree_with_own_direction_mean":
                        plus["sign_agreement_fraction"] == 1.0 and
                        minus["sign_agreement_fraction"] == 1.0,
                    "smaller_to_larger_normalized_magnitude_ratio":
                        min(abs(p["mean"]), abs(n["mean"])) / largest
                        if largest > 0 else None,
                })
            sensors[sensor] = axes
        comparisons.append({"mask": mask, "pulse_ms": ms, "sensors": sensors})
    return comparisons


def summarize_response_coefficients(response_runs: list[dict]) -> dict:
    """Empirical pulse response, not PD gains or a linear plant identification."""
    grouped = defaultdict(list)
    for run in response_runs:
        request = run["request"]
        if (not request or not run["completed"] or
                not run["request_bounds_ok"] or not run["observed_output_bounds_ok"] or
                not run["requested_output_seen"]):
            continue
        dose = request["requested_permille"] / 1000 * request["pulse_ms"] / 1000
        key = (request["mask"], request["pulse_ms"], 1 if dose > 0 else -1)
        grouped[key].append((run, dose))
    coefficients = []
    for (mask, ms, sign), trials in sorted(grouped.items()):
        sensors = {}
        for sensor in ("body", "seat"):
            axes = []
            for axis, name in enumerate(("roll", "pitch")):
                valid = [(r, dose) for r, dose in trials
                         if r["post_minus_pre_mean"][sensor][axis] is not None]
                deltas = [r["post_minus_pre_mean"][sensor][axis] / 1000 for r, _ in valid]
                # Normalized by the signed requested pulse dose. This is an
                # empirical response for this amplitude, duration and load only.
                values = [delta / dose for delta, (_, dose) in zip(deltas, valid)]
                direction = (1 if statistics.fmean(values) > 0 else -1) if values else 0
                axes.append({
                    "axis": name,
                    "post_minus_pre_deg": describe(deltas),
                    "deg_per_signed_duty_second": describe(values),
                    "sign_agreement_fraction": sum(v * direction > 0 for v in values) / len(values)
                    if values else None,
                    "minimum_pre_packets": min((r["pose_by_phase_unique_rx"]["pre"][sensor][axis]["n"]
                                                for r, _ in valid), default=0),
                    "minimum_post_packets": min((r["pose_by_phase_unique_rx"]["post"][sensor][axis]["n"]
                                                 for r, _ in valid), default=0),
                })
            sensors[sensor] = axes
        coefficients.append({
            "mask": mask, "motors": [name for i, name in enumerate(MOTORS) if mask & (1 << i)],
            "pulse_ms": ms, "direction": sign, "completed_trials": len(trials),
            "sensors": sensors,
        })
    pair_comparisons = []
    by_key = {(c["mask"], c["pulse_ms"], c["direction"]): c for c in coefficients}
    for (mask, ms, sign), pair in by_key.items():
        if mask not in (9, 6):
            continue
        singles = [by_key.get((1 << i, ms, sign)) for i in range(4) if mask & (1 << i)]
        if any(c is None for c in singles):
            continue
        comparison = {"mask": mask, "pulse_ms": ms, "direction": sign, "sensors": {}}
        for sensor in ("body", "seat"):
            axes = []
            for axis in range(2):
                actual = pair["sensors"][sensor][axis]["deg_per_signed_duty_second"]
                predicted = [c["sensors"][sensor][axis]["deg_per_signed_duty_second"] for c in singles]
                if actual["n"] and all(p["n"] for p in predicted):
                    total = sum(p["mean"] for p in predicted)
                    axes.append({"single_sum": total, "measured_pair": actual["mean"],
                                 "pair_minus_single_sum": actual["mean"] - total})
                else:
                    axes.append(None)
            comparison["sensors"][sensor] = axes
        pair_comparisons.append(comparison)
    return {
        "groups": coefficients,
        "pair_vs_single_sum": pair_comparisons,
        "bidirectional_consistency": summarize_bidirectional_consistency(coefficients),
        "feedback_kp_kd": None,
        "limits": [
            "Coefficients describe observed pose change per signed requested duty-second, not controller gains.",
            "A matching PWM log is not electrical or physical motion confirmation.",
            "Positive/negative pulses do not prove return to the same mechanical position.",
            "Bidirectional agreement and amplitude ratios are descriptive checks, not PD tuning or stability criteria.",
            "One amplitude and sparse seat reception cannot identify delay, damping or safe final PD gains.",
        ],
    }


def analyze(text: str) -> dict:
    rows: dict[tuple[int, int, int], dict[str, list[int]]] = defaultdict(dict)
    shadow_rows = {}
    response_rows = {}
    feedback_rows = {}
    web_rows = {}
    runtime_rows = {}
    events = []
    malformed = []
    conflicts = []
    session = 0
    for line_number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if line.startswith("#DIAG,firmware="):
            session += 1
        if line.startswith(("#DIAG,", "#STEP,", "#QUIET,", "#PROBE,", "#REG,", "#IMUCAL,", "#RESPONSE,", "#FEEDBACK,", "#WEBPD,", "#AUTO,", "#RESET,")):
            parts = next(csv.reader([line]))
            event = {"session": session, "line": line_number, "type": parts[0]}
            event["details"] = parts[1:]
            fields = dict(part.split("=", 1) for part in parts[1:] if "=" in part)
            event.update(fields)
            if len(parts) > 1 and "=" not in parts[1]:
                event["event"] = parts[1]
            events.append(event)
            continue
        tag = line.split(",", 1)[0]
        if tag not in FIELD_COUNTS and tag not in LIVE_FIELD_COUNTS:
            continue
        try:
            fields = next(csv.reader([line]))
            if len(fields) != (LIVE_FIELD_COUNTS[tag] if tag in LIVE_FIELD_COUNTS else FIELD_COUNTS[tag]):
                raise ValueError("field count")
            values = [int(field) for field in fields[1:]]
        except (ValueError, csv.Error):
            malformed.append(line_number)
            continue
        key = (session, values[0], values[1])
        if tag in LIVE_FIELD_COUNTS:
            live_rows = {"P": shadow_rows, "R": response_rows, "B": feedback_rows, "W": web_rows, "A": runtime_rows}[tag]
            if key in live_rows and live_rows[key] != values:
                conflicts.append({"line": line_number, "key": key, "tag": tag})
            live_rows[key] = values
            continue  # Live-only P/R/B/W are never required for a raw dump.
        if tag in rows[key] and rows[key][tag] != values:
            conflicts.append({"line": line_number, "key": key, "tag": tag})
        rows[key][tag] = values  # Live trace and later dump may contain the same record.

    grouped = defaultdict(list)
    incomplete = 0
    for (boot, run, index), blocks in rows.items():
        if set(blocks) != set(FIELD_COUNTS):
            incomplete += 1
            continue
        grouped[(boot, run)].append((index, blocks))

    runs = []
    for (boot, run), samples in sorted(grouped.items()):
        samples.sort(key=lambda entry: entry[0])
        run_events = [e for e in events if e["session"] == boot and e.get("run") == str(run)]
        label = next((e.get("label") for e in run_events if e.get("event") == "begin"), "boot")
        response = label == "response" or any(s["D"][3] in RESPONSE_PHASES for _, s in samples)
        feedback = label == "body_feedback" or any(s["D"][3] in FEEDBACK_PHASES for _, s in samples)
        runtime = label == "body_runtime" or any(b == boot and r == run for b, r, _ in runtime_rows) or (
            any(s["D"][3] == 14 for _, s in samples) and any(
                e["session"] == boot and (firmware_version(e, 7) or firmware_version(e, 8))
                for e in events))
        guarded = runtime and any(e["session"] == boot and (
            firmware_version(e, 8) or
            (e.get("run") == str(run) and e.get("control") == "PULSE_GUARDED")) for e in events)
        web = not runtime and (label == "web_body_pd" or any(s["D"][3] == 14 for _, s in samples))
        gaps = [elapsed_ms(b[1]["D"][2], a[1]["D"][2]) for a, b in zip(samples, samples[1:])]
        quiet_samples = [s for _, s in samples if s["D"][3] in (1, 8, 11) or
                         (s["D"][3] == 4 and label in ("quiet", "rest", "imu_cal"))]
        chassis_unique = {s["C"][2]: s["C"][3:9] for s in quiet_samples if s["D"][9] & 4}
        seat_unique = {s["S"][2]: s["S"][4:10] for s in quiet_samples if s["D"][9] & 8}
        steps = []
        by_step = defaultdict(list)
        for _, sample in samples:
            if sample["D"][3] in (2, 9, 12, 14) and sample["D"][7]:
                by_step[sample["D"][4]].append(sample)
        for step, drive_samples in sorted(by_step.items()):
            per_motor = []
            for motor in range(4):
                speeds = []
                applied = []
                for sample in drive_samples:
                    d, e = sample["D"], sample["E"]
                    if d[11] > 0 and not (response or feedback or web or runtime):
                        speeds.append(e[10 + motor] * 1_000_000 / d[11])
                    if d[7] & (1 << motor):
                        applied.append(e[14 + motor])
                per_motor.append({
                    "motor": MOTORS[motor],
                    "selected": bool(drive_samples[0]["D"][5] & (1 << motor)),
                    "observed_count_change": drive_samples[-1]["E"][6 + motor] -
                                             drive_samples[0]["E"][6 + motor],
                    "mean_cps_from_last_update": statistics.fmean(speeds) if speeds else None,
                    "mean_applied_permille": statistics.fmean(applied) if applied else None,
                    "encoder_trust": "untrusted_report_only" if response or feedback or web or runtime else "not_verified",
                })
            steps.append({"step": step, "drive_records": len(drive_samples), "motors": per_motor})
        runs.append({
            "session": boot,
            "run_id": run,
            "label": label,
            "kind": ("guarded_body_pd" if guarded else "continuous_body_pd") if runtime else ("bounded_web_body_pd" if web else (
                    "bounded_body_feedback" if feedback else ("bounded_motor_response" if response else "legacy_or_passive"))),
            "complete_records": len(samples),
            "record_gap_ms": describe(gaps),
            "max_loop_interval_us": max(s["D"][11] for _, s in samples),
            "fault_codes": sorted({s["D"][10] for _, s in samples}),
            "fresh_chassis_records": sum(bool(s["D"][9] & 4) for _, s in samples),
            "fresh_seat_records": sum(bool(s["D"][9] & 8) for _, s in samples),
            "chassis_quiet_mg_mdps": [describe([v[axis] for v in chassis_unique.values()]) for axis in range(6)],
            "seat_quiet_mg_mdps": [describe([v[axis] for v in seat_unique.values()]) for axis in range(6)],
            "steps": steps,
            "events": run_events,
        })
    shadow_grouped = defaultdict(list)
    for (boot, run, index), values in sorted(shadow_rows.items()):
        shadow_grouped[(boot, run)].append(values)
    shadow_runs = []
    for (boot, run), values in sorted(shadow_grouped.items()):
        # A 10 Hz trace can repeat the last paired PD prediction. Deduplicate
        # by last_pd_ms; do not count held predictions as new control updates.
        predictions = {v[11]: v for v in values if v[4] & (1 << 3)}
        max_selected = max(sum(duty != 0 for duty in v[19:23]) for v in values)
        max_duty = max(abs(duty) for v in values for duty in v[19:23])
        shadow_runs.append({
            "session": boot, "run_id": run, "trace_rows": len(values),
            "states": sorted({v[3] for v in values}),
            "calibration_ids": sorted({v[5] for v in values}),
            "chassis_sample_dt_ms": describe([v[6] for v in values]),
            "seat_packet_dt_ms": describe([v[7] for v in values]),
            "observed_unique_predictions": len(predictions),
            "flag_row_counts": {name: sum(bool(v[4] & (1 << bit)) for v in values)
                                for bit, name in enumerate(SHADOW_FLAG_NAMES)},
            "prediction_error_units": ["roll_mdeg", "pitch_mdeg", "heave_mmps2"],
            "prediction_errors": [describe([v[12 + axis] for v in predictions.values()])
                                  for axis in range(3)],
            "max_virtual_selected_motors": max_selected,
            "max_abs_virtual_permille": max_duty,
            "virtual_bounds_ok": max_selected <= 2 and max_duty <= 300 and all(
                v[18] in (0, 6, 9) and all(duty == 0 or v[18] & (1 << motor)
                                         for motor, duty in enumerate(v[19:23])) for v in values),
            "actual_output_nonzero_rows": sum(
                bool(blocks["D"][7]) or any(blocks["E"][14:18])
                for (b, r, _), blocks in rows.items()
                if b == boot and r == run and "D" in blocks and "E" in blocks),
        })
    response_grouped = defaultdict(list)
    for (boot, run, index), values in sorted(response_rows.items()):
        response_grouped[(boot, run)].append((index, values))
    # R also accompanies feedback trials. Do not treat those adaptive pulses as
    # fixed-dose response experiments or supply open-loop response coefficients.
    feedback_grouped = defaultdict(list)
    for (boot, run, index), values in sorted(feedback_rows.items()):
        feedback_grouped[(boot, run)].append(values)
    feedback_keys = set(feedback_grouped) | {
        (r["session"], r["run_id"]) for r in runs if r["kind"] == "bounded_body_feedback"
    } | {(e["session"], int(e["run"])) for e in events
         if e["type"] == "#FEEDBACK" and e.get("event") == "begin" and e.get("run", "").isdigit()}
    web_grouped = defaultdict(list)
    runtime_grouped = defaultdict(list)
    for (boot, run, _), values in sorted(runtime_rows.items()):
        runtime_grouped[(boot, run)].append(values)
    runtime_keys = set(runtime_grouped) | {
        (r["session"], r["run_id"]) for r in runs if r["kind"] in ("continuous_body_pd", "guarded_body_pd")
    } | {(e["session"], int(e["run"])) for e in events
         if e["type"] == "#WEBPD" and e.get("control") in ("CONTINUOUS", "PULSE_GUARDED") and e.get("run", "").isdigit()}
    for (boot, run, _), values in sorted(web_rows.items()):
        web_grouped[(boot, run)].append(values)
    web_keys = (set(web_grouped) | {
        (r["session"], r["run_id"]) for r in runs if r["kind"] == "bounded_web_body_pd"
    } | {(e["session"], int(e["run"])) for e in events
         if e["type"] == "#WEBPD" and e.get("event") == "on" and e.get("run", "").isdigit()}) - runtime_keys
    # Raw dumps still identify response runs even if the live R rows were lost.
    response_keys = (set(response_grouped) | {
        (run["session"], run["run_id"]) for run in runs if run["kind"] == "bounded_motor_response"
    }) - feedback_keys - web_keys - runtime_keys
    response_runs = []
    for boot, run in sorted(response_keys):
        values = response_grouped[(boot, run)]
        samples = grouped[(boot, run)]
        run_events = [e for e in events if e["session"] == boot and e.get("run") == str(run)]
        request = next((e for e in run_events if e["type"] == "#RESPONSE" and "pulse_ms" in e), None)
        request_ok = None
        request_values = None
        if request is not None:
            try:
                mask, duty, ms = (int(request[k]) for k in ("mask", "requested_permille", "pulse_ms"))
                request_ok = (mask in RESPONSE_ALLOWED_MASKS and
                              0 < abs(duty) <= RESPONSE_MAX_PERMILLE and
                              20 <= ms <= 250)
                request_values = {"mask": mask, "requested_permille": duty, "pulse_ms": ms}
            except (ValueError, KeyError):
                request_ok = False
        observed_outputs = [(s["D"][7], s["E"][14:18]) for _, s in samples]
        observed_outputs.extend((v[17], v[18:22]) for _, v in values)
        requested_output_seen = False
        if request_ok:
            expected_mask = request_values["mask"]
            expected_abs_duty = abs(request_values["requested_permille"])
            requested_output_seen = any(mask == expected_mask and all(
                abs(duties[i]) == expected_abs_duty if expected_mask & (1 << i)
                else duties[i] == 0 for i in range(4)) for mask, duties in observed_outputs)
        pose_by_phase = {}
        raw_by_phase = {}
        for phase, name in RESPONSE_PHASES.items():
            body, seat = {}, {}
            raw_body, raw_seat = {}, {}
            for _, blocks in samples:
                if blocks["D"][3] != phase:
                    continue
                if blocks["D"][9] & 4:
                    raw_body[blocks["C"][2]] = blocks["C"][3:9]
                if blocks["D"][9] & 8:
                    raw_seat[blocks["S"][2]] = blocks["S"][4:10]
            raw_by_phase[name] = {
                "body": [describe([p[axis] for p in raw_body.values()]) for axis in range(6)],
                "seat": [describe([p[axis] for p in raw_seat.values()]) for axis in range(6)],
            }
            for index, v in values:
                blocks = rows.get((boot, run, index), {})
                if set(blocks) != set(FIELD_COUNTS) or blocks["D"][3] != phase:
                    continue
                # Held 5 Hz seat poses must not acquire 20 Hz statistical weight.
                if blocks["D"][9] & 4 and v[5] & 1 and v[3] == 2 and not v[5] & (1 << 8):
                    body[blocks["C"][2]] = [v[6], v[7], v[10]]
                if blocks["D"][9] & 8 and v[5] & 2 and v[3] == 2 and not v[5] & (1 << 8):
                    seat[blocks["S"][2]] = [v[8], v[9], v[11]]
            pose_by_phase[name] = {
                "body": [describe([p[axis] for p in body.values()]) for axis in range(3)],
                "seat": [describe([p[axis] for p in seat.values()]) for axis in range(3)],
            }
        observed_bounds_ok = all(
            mask in (0, *RESPONSE_ALLOWED_MASKS) and mask.bit_count() <= 2 and
            sum(duty != 0 for duty in duties) <= 2 and
            all(abs(duty) <= RESPONSE_MAX_PERMILLE and
                (duty == 0 or mask & (1 << motor))
                for motor, duty in enumerate(duties))
            for mask, duties in observed_outputs
        ) if observed_outputs else None
        response_runs.append({
            "session": boot, "run_id": run, "trace_rows": len(values),
            "request": request_values,
            "completed": any(e.get("event") == "response_complete" for e in run_events) and not any(
                e.get("event") in ("aborted", "stopped") for e in run_events),
            "request_bounds_ok": request_ok,
            "requested_output_seen": requested_output_seen,
            "observed_output_bounds_ok": observed_bounds_ok,
            "max_observed_enabled_motors": max((mask.bit_count() for mask, _ in observed_outputs), default=0),
            "max_observed_abs_permille": max((abs(d) for _, duties in observed_outputs for d in duties), default=0),
            "seat_packet_dt_ms": describe([v[13] for _, v in values]),
            "pose_units": ["roll_mdeg", "pitch_mdeg", "vertical_linear_mmps2"],
            "pose_by_phase_unique_rx": pose_by_phase,
            "raw_imu_native_units": ["Ax_mg", "Ay_mg", "Az_mg", "Gx_mdps", "Gy_mdps", "Gz_mdps"],
            "raw_imu_by_phase_unique_rx": raw_by_phase,
            "post_minus_pre_mean": {
                sensor: [
                    pose_by_phase["post"][sensor][axis]["mean"] - pose_by_phase["pre"][sensor][axis]["mean"]
                    if pose_by_phase["post"][sensor][axis]["n"] and pose_by_phase["pre"][sensor][axis]["n"] else None
                    for axis in range(3)
                ] for sensor in ("body", "seat")
            },
            "encoder_trust": "untrusted_report_only",
            "closed_loop_gain_tuning_ready": False,
            "events": run_events,
        })
    feedback_runs = []
    for boot, run in sorted(feedback_keys):
        values = feedback_grouped[(boot, run)]
        samples = grouped[(boot, run)]
        run_events = [e for e in events if e["session"] == boot and e.get("run") == str(run)]
        request = next((e for e in run_events if e["type"] == "#FEEDBACK" and
                        e.get("event") == "begin"), None)
        request_values, request_ok = None, None
        if request:
            try:
                keys = ("mode", "run_ms", "kp_milli", "kd_milli", "target_roll_mdeg", "target_pitch_mdeg", "cal_id")
                request_values = {k: int(request[k]) for k in keys}
                q = request_values
                request_ok = (q["mode"] in (0, 1, 2) and 100 <= q["run_ms"] <= 1000 and
                              (q["mode"] != 0 or q["run_ms"] == 100) and
                              0 < q["kp_milli"] <= 10000 and 0 <= q["kd_milli"] <= 1000 and
                              abs(q["target_roll_mdeg"]) <= 1000 and abs(q["target_pitch_mdeg"]) <= 1000)
            except (KeyError, ValueError):
                request_ok = False
        pulse_events = [e for e in run_events if e["type"] == "#FEEDBACK" and e.get("event") == "pulse"]
        pulses, pulse_events_ok = [], True
        for event in pulse_events:
            try:
                pulse = {k: int(event[k]) for k in ("mask", "requested_permille", "pulse_ms", "pulses", "on_budget_ms")}
                pulses.append(pulse)
                pulse_events_ok &= (pulse["mask"] in (6, 9) and abs(pulse["requested_permille"]) == 400 and
                                    20 <= pulse["pulse_ms"] <= 100 and 1 <= pulse["pulses"] <= 2 and
                                    pulse["on_budget_ms"] <= 200)
            except (ValueError, KeyError):
                pulse_events_ok = False
        if pulses:
            total_reserved = 0
            for n, p in enumerate(pulses, 1):
                total_reserved += p["pulse_ms"]
                pulse_events_ok &= p["pulses"] == n and p["on_budget_ms"] == total_reserved
            pulse_events_ok &= len(pulses) <= (1 if request_values and request_values["mode"] == 0 else 2)
        outputs = [(s["D"][7], s["E"][14:18]) for _, s in samples]
        outputs.extend((v[18], v[19:23]) for v in values)
        observed_bounds = all(
            mask in (0, 6, 9) and all(
                abs(d) == 400 if mask & (1 << i) else d == 0 for i, d in enumerate(duties)) and
            (mask == 0 or len({d for d in duties if d != 0}) == 1)
            for mask, duties in outputs) if outputs else None
        unique = {}
        for v in values:
            blocks = rows.get((boot, run, v[1]), {})
            # Count held diagnostics once per actual body sample, not TTL row.
            if ("C" in blocks and "D" in blocks and blocks["D"][3] == 12 and
                    blocks["D"][9] & 4 and v[23] <= 30):
                unique[blocks["C"][2]] = v
        # PRE can carry counters from the preceding completed trial; outside
        # RUN the diagnostic errors are held values, not new PD decisions.
        budget_values = [v for v in values if not rows.get((boot, run, v[1]), {}).get("D") or
                         rows[(boot, run, v[1])]["D"][3] in (12, 13)]
        finish = next((e for e in run_events if e["type"] == "#FEEDBACK" and e.get("event") == "complete"), None)
        reduction = None
        if finish:
            try:
                reduction = int(finish["before_mdeg"]) - int(finish["after_mdeg"])
            except (KeyError, ValueError):
                pass
        feedback_runs.append({
            "session": boot, "run_id": run, "request": request_values, "request_bounds_ok": request_ok,
            "trace_rows": len(values), "unique_fresh_body_samples": len(unique),
            "completed": finish is not None and not any(e.get("event") in ("aborted", "stopped") for e in run_events),
            "pulse_requests": pulses, "pulse_event_bounds_ok": pulse_events_ok if pulse_events else None,
            "observed_output_bounds_ok": observed_bounds,
            "any_actual_pwm_seen": any(mask and any(duties) for mask, duties in outputs),
            "max_observed_enabled_motors": max((m.bit_count() for m, _ in outputs), default=0),
            "max_observed_abs_permille": max((abs(d) for _, ds in outputs for d in ds), default=0),
            "max_reported_reserved_on_ms": max((v[17] for v in budget_values), default=None),
            "trace_budget_bounds_ok": all(0 <= v[16] <= 2 and 0 <= v[17] <= 200 for v in budget_values) if budget_values else None,
            "body_error_mdeg": [describe([v[5+a] for v in unique.values()]) for a in range(2)],
            "body_rate_mdps": [describe([v[7+a] for v in unique.values()]) for a in range(2)],
            "body_demand_mdps": [describe([v[9+a] for v in unique.values()]) for a in range(2)],
            "max_error_norm_deg": max((math.hypot(v[5], v[6])/1000 for v in unique.values()), default=None),
            "reported_error_norm_reduction_mdeg": reduction,
            "completion_outputs_off_reported": finish.get("outputs_off") == "1" if finish else None,
            "encoder_trust": "untrusted_report_only", "seat_role": "report_only",
            "final_pd_gains": None, "stability_validated": False, "events": run_events,
        })
    web_runs = []
    for boot, run in sorted(web_keys):
        values = web_grouped[(boot, run)]
        samples = grouped[(boot, run)]
        run_events = [e for e in events if e["session"] == boot and e.get("run") == str(run)]
        outputs = [(s["D"][7], s["E"][14:18]) for _, s in samples]
        outputs.extend((v[14], v[15:19]) for v in values)
        unique = {}
        for v in values:
            blocks = rows.get((boot, run, v[1]), {})
            if ("C" in blocks and "D" in blocks and blocks["D"][3] == 14 and
                    blocks["D"][9] & 4 and v[3] == 1 and v[4] == 0 and v[20] <= 500 and v[21] <= 30):
                unique[blocks["C"][2]] = v
        pulses, pulse_events_ok = [], True
        for event in run_events:
            if event["type"] != "#WEBPD" or event.get("event") != "pulse":
                continue
            try:
                p = {k: int(event[k]) for k in ("mask", "requested_permille", "pulse_ms", "on_budget_ms")}
                pulses.append(p)
                pulse_events_ok &= (p["mask"] in (6, 9) and 400 <= abs(p["requested_permille"]) <= 500 and
                                    20 <= p["pulse_ms"] <= 100 and 0 <= p["on_budget_ms"] <= 600)
            except (KeyError, ValueError):
                pulse_events_ok = False
        if pulses:
            total = 0
            for p in pulses:
                total += p["pulse_ms"]
                pulse_events_ok &= p["on_budget_ms"] == total
        web_runs.append({
            "session": boot, "run_id": run, "trace_rows": len(values),
            "unique_fresh_body_samples": len(unique),
            "any_actual_pwm_seen": any(mask and any(ds) for mask, ds in outputs),
            "observed_output_bounds_ok": all(mask in (0, 6, 9) and all(
                400 <= abs(d) <= 500 if mask & (1 << i) else d == 0 for i, d in enumerate(ds)) and
                (mask == 0 or len({d for d in ds if d != 0}) == 1)
                for mask, ds in outputs) if outputs else None,
            "max_observed_enabled_motors": max((m.bit_count() for m, _ in outputs), default=0),
            "max_observed_abs_permille": max((abs(d) for _, ds in outputs for d in ds), default=0),
            "max_reported_reserved_on_ms": max((v[19] for v in values), default=None),
            "trace_budget_bounds_ok": all(0 <= v[19] <= 600 for v in values) if values else None,
            "pulse_requests": pulses, "pulse_event_bounds_ok": pulse_events_ok if pulses else None,
            "body_error_mdeg": [describe([v[6+a] for v in unique.values()]) for a in range(2)],
            "body_rate_mdps": [describe([v[8+a] for v in unique.values()]) for a in range(2)],
            "body_demand_mdps": [describe([v[10+a] for v in unique.values()]) for a in range(2)],
            "outputs_off_reported": any(e["type"] == "#WEBPD" and e.get("event") == "off" and
                                        e.get("outputs_off") == "1" for e in run_events),
            "encoder_trust": "untrusted_report_only", "seat_role": "report_only", "heave": "off",
            "final_pd_gains": None, "stability_validated": False, "events": run_events,
        })
    runtime_runs = []
    for boot, run in sorted(runtime_keys):
        values = runtime_grouped[(boot, run)]
        samples = grouped[(boot, run)]
        run_events = [e for e in events if e["session"] == boot and e.get("run") == str(run)]
        guarded = any(e["session"] == boot and (
            firmware_version(e, 8) or
            (e.get("run") == str(run) and e.get("control") == "PULSE_GUARDED")) for e in events)
        pulse_policy = guarded_pulse_policy(events, boot) if guarded else None
        pulse_requests = []
        invalid_request = False
        for e in run_events:
            if not guarded or e["type"] != "#WEBPD" or e.get("event") != "pulse":
                continue
            try:
                request = {k: int(e[k]) for k in ("mask", "requested_permille", "pulse_ms", "window_starts", "on_budget_ms")}
                request["time_ms"] = int(e["t_ms"]) if "t_ms" in e else None
                pulse_requests.append(request)
            except (KeyError, ValueError):
                invalid_request = True
        outputs = [(s["D"][7], s["E"][14:18]) for _, s in samples]
        outputs.extend((v[14], v[15:19]) for v in values)
        unique = {}
        for v in values:
            blocks = rows.get((boot, run, v[1]), {})
            if ("C" in blocks and "D" in blocks and blocks["D"][3] == 14 and blocks["D"][9] & 4 and
                    v[3] == 1 and v[4] == 0 and v[21] <= 30 and v[22] in (0, 1) and
                    (v[22] == 0 or v[20] <= 500)):
                unique[blocks["C"][2]] = v
        runtime_runs.append({
            "session": boot, "run_id": run, "trace_rows": len(values),
            "control": "PULSE_GUARDED" if guarded else "CONTINUOUS",
            "unique_fresh_body_samples": len(unique),
            "sources": sorted({"WEB" if v[22] else "AUTO" for v in values if v[22] in (0, 1)}),
            "any_actual_pwm_seen": any(mask and any(ds) for mask, ds in outputs),
            "observed_output_bounds_ok": all(mask in (0, 6, 9) and all(
                400 <= abs(d) <= (400 if guarded else 500) if mask & (1 << i) else d == 0 for i, d in enumerate(ds)) and
                (mask == 0 or len({d for d in ds if d != 0}) == 1) for mask, ds in outputs) if outputs else None,
            "max_observed_enabled_motors": max((m.bit_count() for m, _ in outputs), default=0),
            "max_observed_abs_permille": max((abs(d) for _, ds in outputs for d in ds), default=0),
            "max_control_updates": max((v[19] for v in values), default=None),
            "pulse_requests": pulse_requests,
            "pulse_policy": pulse_policy,
            "requested_pulse_bounds_ok": (not invalid_request and pulse_policy['known_consistent'] and all(
                p["mask"] in (6, 9) and abs(p["requested_permille"]) == 400 and
                pulse_policy['min_pulse_ms'] <= p["pulse_ms"] <= pulse_policy['max_pulse_ms'] and
                1 <= p["window_starts"] <= pulse_policy['max_starts'] and
                p["pulse_ms"] <= p["on_budget_ms"] <= pulse_policy['max_on_ms'] for p in pulse_requests))
                if guarded and (pulse_requests or invalid_request) else None,
            "exact_drive_time_verified": False, # 20 Hz snapshots can miss a short pulse.
            "stop_reason_names": sorted({e["reason_name"] for e in run_events if "reason_name" in e}),
            "body_error_mdeg": [describe([v[6+a] for v in unique.values()]) for a in range(2)],
            "body_rate_mdps": [describe([v[8+a] for v in unique.values()]) for a in range(2)],
            "body_demand_mdps": [describe([v[10+a] for v in unique.values()]) for a in range(2)],
            "outputs_off_reported": any(e["type"] == "#WEBPD" and e.get("event") == "off" and
                                        e.get("outputs_off") == "1" for e in run_events),
            "encoder_trust": "untrusted_report_only", "seat_role": "report_only", "heave": "off",
            "final_pd_gains": None, "stability_validated": False, "events": run_events,
        })
    return {
        "format": "commissioning-v8" if any(r["control"] == "PULSE_GUARDED" for r in runtime_runs) or any(
            firmware_version(e, 8) for e in events
        ) else ("commissioning-v7" if runtime_keys or any(
            e.get("firmware", "").endswith("-v7") or e.get("version") == "7" for e in events
        ) else ("commissioning-v6" if web_keys or any(
            e.get("firmware", "").endswith("-v6") or e.get("version") == "6" for e in events
        ) else ("commissioning-v5" if feedback_keys or any(
            e.get("firmware", "").endswith("-v5") or e.get("version") == "5" for e in events
        ) else ("commissioning-v4" if any(
            e.get("firmware", "").endswith("-v4") or e.get("version") == "4" for e in events
        ) else ("commissioning-v3" if response_keys or any(
            "firmware" in e and e["firmware"].endswith("-v3") for e in events
        ) else ("commissioning-v2" if shadow_rows else "commissioning-v1")))))),
        "runs": runs,
        "shadow_runs": shadow_runs,
        "response_runs": response_runs,
        "body_feedback_runs": feedback_runs,
        "web_body_pd_runs": web_runs,
        "continuous_body_pd_runs": [r for r in runtime_runs if r["control"] == "CONTINUOUS"],
        "guarded_body_pd_runs": [r for r in runtime_runs if r["control"] == "PULSE_GUARDED"],
        "response_coefficients": summarize_response_coefficients(response_runs),
        "complete_records": sum(run["complete_records"] for run in runs),
        "incomplete_records": incomplete,
        "malformed_lines": malformed,
        "conflicting_duplicate_rows": conflicts,
        "events": events,
        "notes": [
            "Raw encoder counts are retained; RPM depends on unconfirmed 15 vs 17 PPR.",
            "A/B sampled edges are lower bounds; skipped_or_invalid can also mean sampling aliasing.",
            "Seat timestamps are STM32 receive times, not synchronized IMU acquisition timestamps.",
            "Observed drive count change excludes the unsampled beginning/end; prefer #STEP summaries.",
            "No control gains or direction signs are automatically applied by this script.",
            "P rows are virtual PD predictions, not measured or applied motor outputs.",
            "Seat packet sequences do not identify independent sensor acquisitions; firmware cannot prove sensor freshness beyond packet metadata.",
            "R contains measured IMU estimates and applied PWM, not a new closed-loop controller.",
            "B is bounded chassis P/PD diagnostics: demand/projected duty is not applied PWM; pulse budgets are reserved durations, not measured travel.",
            "W is bounded web chassis PD: 40..50% applied pair PWM is separate from demand/projection; 600ms reservation is not an endstop or position measurement.",
            "A is chassis AUTO/WEB PD: v7 continuous or v8 guarded pulses. control_updates is not a time/travel budget. Actual PWM is separate from projected duty.",
            "Feedback completion/error reduction does not validate stability or automatically choose final gains.",
            "Response encoder counts are untrusted: no encoder speed, RPM, travel limit or control gains are inferred.",
            "Response bounds describe observed rows only; trace gaps cannot certify pulse duration or physical travel safety.",
            "At 5 Hz seat reception a 50 ms pulse may contain no new seat sample; only coarse direction/post-pose can be assessed.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    args = parser.parse_args()
    result = analyze(args.log.read_text(encoding="utf-8-sig", errors="replace"))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
