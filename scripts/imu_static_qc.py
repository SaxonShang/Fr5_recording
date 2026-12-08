"""Summarize ZED X static IMU CSVs using the integer SDK timestamps."""

import argparse
import csv
import json
import math
import shutil
import statistics
import time
from pathlib import Path


FIELDS = ["zed_imu_timestamp_ns", "ax", "ay", "az", "gx", "gy", "gz", "temperature_c"]
NS_PER_S = 1_000_000_000
GAP_NS = 10_000_000


def summarize(path: Path) -> dict:
    intervals = []
    gaps = []
    temperatures = []
    samples = invalid_rows = non_increasing = 0
    first_ns = last_ns = None

    with path.open(encoding="utf-8", newline="") as stream:
        if next(csv.reader([stream.readline()]), None) != FIELDS:
            raise ValueError(f"Unexpected CSV header: {path}")

        for line in stream:
            # A snapshot of an active run can end in a partial line.
            if not line.endswith("\n"):
                break
            row = next(csv.reader([line]))
            try:
                if len(row) != len(FIELDS):
                    raise ValueError("wrong field count")
                stamp = int(row[0])
                temperature = float(row[7]) if row[7] else None
                if stamp <= 0 or not all(math.isfinite(float(value)) for value in row[1:7]):
                    raise ValueError("invalid timestamp or IMU value")
                if temperature is not None and not math.isfinite(temperature):
                    raise ValueError("invalid temperature")
            except ValueError:
                invalid_rows += 1
                continue

            samples += 1
            if last_ns is None:
                first_ns = stamp
            elif stamp > last_ns:
                intervals.append(stamp - last_ns)
                if stamp - last_ns > GAP_NS:
                    gaps.append((last_ns, stamp))
            else:
                non_increasing += 1
            last_ns = stamp
            if temperature is not None:
                temperatures.append((stamp, temperature))

    if not intervals:
        raise ValueError(f"No valid interval in {path}")
    duration = (last_ns - first_ns) / NS_PER_S
    median_ns = statistics.median(intervals)
    windows = [
        [temp for stamp, temp in temperatures
         if older * NS_PER_S >= last_ns - stamp > newer * NS_PER_S]
        for older, newer in ((180, 120), (120, 60), (60, -1))
    ]
    return {
        "csv": str(path),
        "bytes": path.stat().st_size,
        "first_device_timestamp_ns": first_ns,
        "last_device_timestamp_ns": last_ns,
        "duration_s": duration,
        "samples": samples,
        "sample_rate_hz": (samples - 1) / duration,
        "median_interval_ms": median_ns / 1e6,
        "max_interval_ms": max(intervals) / 1e6,
        "gap_threshold_ms_exclusive": GAP_NS / 1e6,
        "gap_count": len(gaps),
        "gap_intervals": [
            {"from_s": (before - first_ns) / NS_PER_S,
             "to_s": (after - first_ns) / NS_PER_S,
             "interval_ms": (after - before) / 1e6}
            for before, after in gaps
        ],
        "duration_excluding_gap_intervals_s": duration - sum(
            after - before for before, after in gaps
        ) / NS_PER_S,
        "relative_gap_threshold_ms_exclusive": 1.5 * median_ns / 1e6,
        "relative_gap_count": sum(dt > 1.5 * median_ns for dt in intervals),
        "invalid_rows": invalid_rows,
        "non_increasing_timestamps": non_increasing,
        "temperature_samples": len(temperatures),
        "temperature_c_min": min((temp for _, temp in temperatures), default=None),
        "temperature_c_max": max((temp for _, temp in temperatures), default=None),
        "recent_minute_temperature_c_medians": [
            statistics.median(window) if window else None for window in windows
        ],
        "units": {"time": "ns (ZED SDK)", "acceleration": "m/s^2",
                  "angular_velocity": "deg/s", "temperature": "deg C (ZED IMU)"},
    }


def write_report(path: Path, report: dict) -> None:
    path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


def monitor(directory: Path) -> None:
    """Start the hour on a passing, thermally stable pilot and check the result."""
    pilot = directory / "pilot.csv"
    status = directory / "exit_status"
    start = directory / "start_60min"
    if start.exists():
        raise RuntimeError("The 60-minute recording has already been requested")

    while not status.exists():
        report = summarize(pilot)
        if report["duration_s"] >= 180:
            if report["invalid_rows"] or report["non_increasing_timestamps"]:
                raise RuntimeError("The pilot contains invalid IMU rows or timestamps")
            if not 180 <= report["sample_rate_hz"] <= 220:
                raise RuntimeError("The pilot's sample rate is outside 180–220 Hz")
            if not (directory / "pilot_report.json").exists():
                write_report(directory / "pilot_report.json", report)
            temps = report["recent_minute_temperature_c_medians"]
            if report["duration_s"] >= 600 and None not in temps and max(temps) - min(temps) <= 0.25:
                estimated_bytes = report["bytes"] / report["duration_s"] * 3600
                if shutil.disk_usage(directory).free < estimated_bytes * 1.1:
                    raise RuntimeError("Insufficient disk space for the 60-minute recording")
                write_report(directory / "warmup_report.json", report)
                start.touch(exist_ok=False)
                print("Pilot verified and temperature stable. Requested the 60-minute recording.", flush=True)
                break
        time.sleep(60)

    while not status.exists() or not status.stat().st_size:
        time.sleep(30)
    if status.read_text(encoding="utf-8").strip() != "0":
        raise RuntimeError("The recorder stopped before completing 60 minutes")
    final = summarize(directory / "zed_imu.csv")
    write_report(directory / "imu_qc_report.json", final)
    if final["duration_s"] < 3600 or final["invalid_rows"] or final["non_increasing_timestamps"]:
        raise RuntimeError("The final IMU CSV failed duration or timestamp validation")
    print("Validated the completed recording and saved imu_qc_report.json.", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path, nargs="?")
    parser.add_argument("--report", type=Path)
    parser.add_argument("--monitor", type=Path, metavar="RUN_DIR")
    args = parser.parse_args()
    if args.monitor:
        monitor(args.monitor)
        return
    if args.csv_path is None:
        parser.error("provide a CSV path or --monitor RUN_DIR")
    report = summarize(args.csv_path)
    if args.report:
        write_report(args.report, report)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
