"""Compare independently labelled stationary reference checks. No platform connection."""

import argparse
import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path

FIELDS = [
    "source",
    "permission_id",
    "session_id",
    "setup_id",
    "view_id",
    "platform",
    "reference_object",
    "expected",
    "observed",
    "ref_range_m",
    "meas_range_m",
    "ref_bearing_deg",
    "meas_bearing_deg",
    "evidence_id",
]


def wrapped(measured, reference):
    """Signed residual, in degrees, with the cut at -180."""
    return (measured - reference + 180) % 360 - 180


def summarize(rows):
    """One independently labelled window per view. Do not treat rays as trials."""
    ids, evidence, context = set(), set(), set()
    counts, ranges, angles = Counter(), [], []
    for row in rows:
        if set(row) != set(FIELDS) or not all(isinstance(v, str) for v in row.values()):
            raise ValueError("Unexpected columns or missing values.")
        if not all(row[k].strip() for k in FIELDS[:9] + ["evidence_id"]):
            raise ValueError("Missing context or review reference.")
        if any(row[k] != row[k].strip() for k in FIELDS[:9] + ["evidence_id"]):
            raise ValueError(
                "Remove leading and trailing whitespace from labels and identifiers."
            )
        if row["source"] not in ("synthetic", "simulation", "field") or row[
            "platform"
        ] not in ("uav", "ugv_proxy", "bench"):
            raise ValueError("Specify source and platform.")
        context.add(
            tuple(
                row[k]
                for k in (
                    "source",
                    "permission_id",
                    "session_id",
                    "setup_id",
                    "platform",
                    "reference_object",
                )
            )
        )
        if len(context) > 1:
            raise ValueError(
                "Separate permissions, sessions, objects, platforms and sensor setups."
            )
        if row["view_id"] in ids or row["evidence_id"] in evidence:
            raise ValueError("Repeated view or evidence window.")
        ids.add(row["view_id"])
        evidence.add(row["evidence_id"])
        exp, seen = row["expected"], row["observed"]
        if exp not in ("in_view", "outside_plane", "absent", "unknown") or seen not in (
            "hit",
            "miss",
            "unknown",
        ):
            raise ValueError("Unknown label.")
        key = {
            ("in_view", "hit"): "detected",
            ("in_view", "miss"): "missed",
            ("absent", "hit"): "false_positive",
            ("absent", "miss"): "clear_control",
        }.get((exp, seen))
        if exp == "outside_plane":
            key = "outside_plane_hit_review" if seen == "hit" else "outside_plane"
        counts[key or "unresolved"] += 1
        # Reject invalid reference values even when the target was missed.
        values = {}
        for field in FIELDS[9:13]:
            if not row[field]:
                continue
            value = float(row[field])
            valid = value > 0 if field.endswith("_m") else abs(value) <= 180
            if not math.isfinite(value) or not valid:
                raise ValueError(
                    "Use positive range and signed bearings in [-180,180]."
                )
            values[field] = value
        if key == "detected":
            if len(values) != 4:
                raise ValueError(
                    "Matched hits require reference and measured ranges and bearings."
                )
            ranges.append(values["meas_range_m"] - values["ref_range_m"])
            angles.append(
                wrapped(values["meas_bearing_deg"], values["ref_bearing_deg"])
            )
        elif row["meas_range_m"] or row["meas_bearing_deg"]:
            raise ValueError(
                "Only matched, independently identified targets have measured residuals."
            )
    if not context:
        raise ValueError("Enter independent reference observations first.")
    keys = [
        "detected",
        "missed",
        "false_positive",
        "clear_control",
        "outside_plane",
        "outside_plane_hit_review",
        "unresolved",
    ]
    return {
        "scope": "stationary_reference_only",
        "source": row["source"],
        "session_id": row["session_id"],
        "platform": row["platform"],
        "setup_id": row["setup_id"],
        "windows": len(ids),
        "counts": {key: counts[key] for key in keys},
        "assessable_target_windows": counts["detected"] + counts["missed"],
        "assessable_empty_controls": counts["false_positive"] + counts["clear_control"],
        "paired_hits": len(angles),
        "mean_absolute_range_error_m": statistics.fmean(map(abs, ranges))
        if ranges
        else None,
        "mean_absolute_bearing_error_deg": statistics.fmean(map(abs, angles))
        if angles
        else None,
        "limitation": "Manual target association. No calibration estimate, clearance or flight score.",
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("file", type=Path)
    args = p.parse_args()
    try:
        with args.file.open(encoding="utf-8-sig", newline="") as f:
            reader = csv.DictReader(f)
            if reader.fieldnames != FIELDS:
                raise ValueError(
                    "Use templates/reference.csv without changing the header."
                )
            print(json.dumps(summarize(reader), indent=2, allow_nan=False))
    except (ValueError, OSError) as exc:
        p.error(str(exc))
