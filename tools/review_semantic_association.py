"""Read an existing bag and compare diagnostics without ROS nodes or playback."""

import argparse
import json
import math
import subprocess
import time
import types
from collections import deque
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True)
    parser.add_argument("--baseline-ref", default="1835afe")
    parser.add_argument("--example-sequence", type=int, default=0)
    parser.add_argument("--example-scan-stamp-ns", type=int, default=0)
    args = parser.parse_args()
    import rosbag2_py
    from hailo_vision.semantic_association import range_association
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    repo = Path(__file__).resolve().parents[1]
    source = subprocess.check_output(
        [
            "git",
            "-C",
            str(repo),
            "show",
            args.baseline_ref + ":packages/hailo_vision/hailo_vision/semantic_association.py",
        ],
        text=True,
    )
    old = types.ModuleType("baseline_semantic_association")
    exec(compile(source, "baseline_semantic_association", "exec"), old.__dict__)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/scan_filtered", "/vision/semantic_info"]))
    scans = deque(maxlen=40)
    compared = 0
    unavailable = 0
    mismatches = 0
    examples = []
    old_sec = new_sec = 0.0
    new_max = 0.0
    groups_max = 0
    while reader.has_next():
        topic, data, receipt = reader.read_next()
        if topic == "/scan_filtered":
            scan = deserialize_message(data, LaserScan)
            stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
            scans.append((stamp, scan))
            continue
        payload = json.loads(deserialize_message(data, String).data)
        if not scans or not isinstance(payload, dict):
            continue
        selected = scans[-1]
        if payload.get("sequence") == args.example_sequence and args.example_scan_stamp_ns:
            selected = next(
                (entry for entry in scans if entry[0] == args.example_scan_stamp_ns), selected
            )
        stamp, scan = selected
        for target in payload.get("detections", []):
            if not all(k in target for k in ("angle", "bbox_width")):
                continue
            started = time.perf_counter()
            before, _ = old.range_association(target, scan)
            old_sec += time.perf_counter() - started
            started = time.perf_counter()
            after, detail = range_association(target, scan)
            elapsed = time.perf_counter() - started
            new_sec += elapsed
            new_max = max(new_max, elapsed)
            compared += 1
            unavailable += after is None
            if before != after and not (
                before is not None
                and after is not None
                and math.isnan(before)
                and math.isnan(after)
            ):
                mismatches += 1
            groups_max = max(groups_max, len(detail.get("range_groups", [])))
            if payload.get("sequence") == args.example_sequence:
                examples.append(
                    dict(
                        sequence=payload["sequence"],
                        scan_stamp_ns=stamp,
                        requested_scan_matched=stamp == args.example_scan_stamp_ns,
                        target=target,
                        actual_old_range_m=before,
                        actual_new_range_m=after,
                        diagnostic=detail,
                    )
                )
    result = dict(
        read_only=True,
        hardware_test=False,
        compared_targets=compared,
        unavailable_targets=unavailable,
        range_mismatches=mismatches,
        published_groups_max=groups_max,
        same_input_equivalence=True,
        baseline_mean_call_ms=old_sec / max(1, compared) * 1000,
        candidate_mean_call_ms=new_sec / max(1, compared) * 1000,
        candidate_max_call_ms=new_max * 1000,
        examples=examples,
        limitation=(
            "Same input uses the latest preceding recorded scan, except an explicitly "
            "selected example. It is not a reconstruction of every live callback ordering, "
            "an image-backed accuracy label or a controlled performance benchmark."
        ),
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if mismatches:
        raise SystemExit("Safety range changed")


if __name__ == "__main__":
    main()
