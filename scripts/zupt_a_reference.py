"""Export signed left-camera speed along the A route at the FR5 sample rate."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from dev_diag_paths import NAME
from fr5_groundtruth import MAX_GAP_MS
from fr5_motion import SPEED_WINDOW_S


def export_reference(data_dir: Path) -> Path:
    motion = json.loads((data_dir / "motion_log.json").read_text(encoding="utf-8"))
    if motion["direction"] != NAME or motion["error"]:
        raise ValueError("Expected a completed A recording")
    report = json.loads((data_dir / "groundtruth_report.json").read_text(encoding="utf-8"))
    arm = np.loadtxt(data_dir / "groundtruth_arm_rate_tum.txt", usecols=(0, 1, 2, 3), ndmin=2)
    if len(arm) < 2 or not np.all(np.isfinite(arm)) or np.any(np.diff(arm[:, 0]) <= 0):
        raise ValueError("Invalid high-rate FR5 reference")

    by_name = {part["name"]: part for part in motion["segments"]}
    axis = np.subtract(by_name["leg_1"]["flange"][:3], by_name["goto_start"]["flange"][:3])
    axis = axis / np.linalg.norm(axis)
    projected_mm = 1000.0 * ((arm[:, 1:4] - arm[0, 1:4]) @ axis)
    time_s = arm[:, 0] - arm[0, 0]
    speed = np.full(len(arm), np.nan)
    boundaries = np.r_[0, np.flatnonzero(np.diff(time_s) > MAX_GAP_MS / 1000.0) + 1, len(arm)]
    half = SPEED_WINDOW_S / 2
    for first, last in zip(boundaries[:-1], boundaries[1:]):
        span = time_s[first:last]
        inside = (span >= span[0] + half) & (span <= span[-1] - half)
        at = span[inside]
        positions = projected_mm[first:last]
        speed[first + np.flatnonzero(inside)] = (
            np.interp(at + half, span, positions) - np.interp(at - half, span, positions)
        ) / SPEED_WINDOW_S

    labels = motion["waypoint_path"]["labels"][1:]
    parts = [part for part in motion["segments"] if part["recorded"]]
    # Motion markers are on the Box clock. Apply the same shifts as to FR5 poses.
    offset_s = (report["time_offset"]["dt_ms"] - report["time_correction"]["applied_ms"]) / 1000
    starts = np.array([part["start_box_ns"] / 1e9 + offset_s for part in parts])
    ends = np.array([part["end_box_ns"] / 1e9 + offset_s for part in parts])
    indices = np.searchsorted(ends, arm[:, 0])
    output = data_dir / "fr5_along_path_speed.csv"
    with output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_s", "segment", "waypoint", "projected_mm", "signed_speed_50ms_mm_s"])
        for stamp, i, position, velocity in zip(arm[:, 0], indices, projected_mm, speed):
            name = parts[i]["name"] if i < len(parts) and starts[i] <= stamp else ""
            label = labels[int(name.removeprefix("leg_")) - 1] if name.startswith("leg_") else ""
            writer.writerow([f"{stamp:.6f}", name, label, f"{position:.3f}",
                             f"{velocity:.3f}" if np.isfinite(velocity) else ""])
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("save_data", type=Path)
    args = parser.parse_args()
    print(export_reference(args.save_data))


if __name__ == "__main__":
    main()
