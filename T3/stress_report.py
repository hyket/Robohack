#!/usr/bin/env python3
"""Summarize stock and tuned policies on a shared MuJoCo stress manifest."""

import argparse
import json
import math
from pathlib import Path
from statistics import median

if __package__:
    from .straight_metrics import episode_metrics
else:
    from straight_metrics import episode_metrics


CASES = ("friction", "pose", "push")
ARMS = ("stock", "tuned")


def read_arm(directory, cases):
    expected = {case["id"] for case in cases}
    actual = {path.stem for path in directory.glob("*.json")}
    if expected != actual:
        raise ValueError(f"{directory}: missing {sorted(expected - actual)}, extra {sorted(actual - expected)}")
    rows = []
    for case in cases:
        path = directory / f"{case['id']}.json"
        trace = json.loads(path.read_text())
        if trace["scenario"] != case or trace["result"]["speed_mps"] != 0.6:
            raise ValueError(f"{path}: scenario or speed differs from the manifest")
        measures = episode_metrics(trace)
        if measures["status"] not in ("success", "fall", "timeout"):
            raise ValueError(f"{path}: unexpected result {measures['status']}")
        if measures["status"] == "success" and not measures["success"]:
            raise ValueError(f"{path}: successful finish absent from trace")
        rows.append({
            "id": case["id"], "family": case["family"],
            "trace": f"{directory.name}/{path.name}", **measures,
        })
    return rows


def summarize(rows):
    successes = [row for row in rows if row["success"]]
    peaks = sorted(row["max_abs_cross_track_m"] for row in successes)
    failures = sorted((row for row in rows if not row["success"]), key=outcome_key, reverse=True)
    worst_walk = max(successes, key=lambda row: row["max_abs_cross_track_m"], default=None)
    return {
        "total": len(rows),
        "successes": len(successes),
        "falls": sum(row["status"] == "fall" for row in rows),
        "timeouts": sum(row["status"] == "timeout" for row in rows),
        "median_time_s": median(row["time_to_3m_s"] for row in successes) if peaks else None,
        "median_peak_lateral_m": median(peaks) if peaks else None,
        "p90_peak_lateral_m": peaks[math.ceil(0.9 * len(peaks)) - 1] if peaks else None,
        "worst_peak_lateral_m": peaks[-1] if peaks else None,
        "successes_over_0_3_m": sum(peak > 0.3 for peak in peaks),
        "failures": [row["id"] for row in failures],
        "worst_success": worst_walk["id"] if worst_walk else None,
        "worst_overall": max(rows, key=outcome_key)["id"] if rows else None,
    }


def outcome_key(row):
    if row["success"]:
        return (0, row["max_abs_cross_track_m"])
    forward = row["forward_m"]
    return (2 if row["status"] == "fall" else 1, -forward if forward is not None else math.inf)


def paired_result(stock, tuned):
    if stock["success"] and tuned["success"]:
        delta = tuned["max_abs_cross_track_m"] - stock["max_abs_cross_track_m"]
        if math.isclose(delta, 0, abs_tol=0.01):
            winner = "within_1_cm"
        else:
            winner = "tuned" if delta < 0 else "stock"
    elif stock["success"] or tuned["success"]:
        winner = "tuned" if tuned["success"] else "stock"
    else:
        winner = "both_failed"
    return {"id": stock["id"], "result": winner}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("directory", type=Path, help="directory containing stock/ and tuned/ episode traces")
    parser.add_argument("--method", required=True, help="description of the simulation and control timing")
    args = parser.parse_args()
    cases = json.loads(args.manifest.read_text())
    ids = [case["id"] for case in cases]
    if len(set(ids)) != len(cases) or set(case["family"] for case in cases) != set(CASES):
        parser.error("expected unique case IDs covering the three stress families")
    runs = {arm: read_arm(args.directory / arm, cases) for arm in ARMS}
    report = {
        "method": args.method,
        "manifest": args.manifest.name,
        "speed_mps": 0.6,
        "by_arm": {
            arm: {
                "overall": summarize(rows),
                "by_family": {family: summarize([row for row in rows if row["family"] == family])
                              for family in CASES},
                "episodes": rows,
            }
            for arm, rows in runs.items()
        },
        "pairs": [paired_result(stock, tuned) for stock, tuned in zip(runs["stock"], runs["tuned"])],
    }
    path = args.directory / "summary.json"
    path.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    for arm, data in report["by_arm"].items():
        print(arm, data["overall"])
    print(path)


if __name__ == "__main__":
    main()
