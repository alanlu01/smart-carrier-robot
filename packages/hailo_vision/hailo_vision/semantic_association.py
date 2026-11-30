"""Small bounded target histories and diagnostic-only range cluster summaries."""

import math
from collections import deque


class TargetRangeHistory:
    """Associate only one unambiguous nearby angle/width track per frame."""

    def __init__(self):
        self.tracks, self.used, self.serial = {}, set(), 0

    def begin_frame(self, now):
        self.used.clear()
        self.tracks = {k: v for k, v in self.tracks.items() if 0 <= now - v["at"] <= 0.5}

    def observe(self, target, distance, now):
        angle, width = float(target["angle"]), float(target["bbox_width"])
        candidates = [
            k
            for k, v in self.tracks.items()
            if k not in self.used
            and v["class"] == target["id"]
            and abs(angle - v["angle"]) <= 6.0
            and 0.6 <= width / max(1.0, v["width"]) <= 1.67
        ]
        if len(candidates) == 1:
            key = candidates[0]
        else:
            self.serial += 1
            key = self.serial
            if len(self.tracks) >= 64:
                self.tracks.pop(min(self.tracks, key=lambda k: self.tracks[k]["at"]))
            self.tracks[key] = {"class": target["id"], "ranges": deque(maxlen=5)}
        track = self.tracks[key]
        track.update(angle=angle, width=width, at=now)
        track["ranges"].append(distance)
        self.used.add(key)
        return min(track["ranges"]), key

    def diagnostics(self, key):
        values = self.tracks[key]["ranges"]
        return dict(
            distance_history_samples=len(values),
            distance_history_span_m=round(max(values) - min(values), 3),
        )


def range_group_diagnostics(values, scan, center_angle):
    """Describe range groups; no candidate below controls motion."""
    groups = []
    for distance, index in values:  # Already sorted by the unchanged range rule.
        delta = math.degrees(
            math.atan2(
                math.sin(scan.angle_min + index * scan.angle_increment - center_angle),
                math.cos(scan.angle_min + index * scan.angle_increment - center_angle),
            )
        )
        if not groups or distance - groups[-1]["far_m"] > 0.15:
            groups.append(
                dict(
                    near_m=distance,
                    far_m=distance,
                    beams=0,
                    center_offset_deg=abs(delta),
                    center_candidate_m=distance,
                )
            )
        group = groups[-1]
        group["far_m"] = distance
        group["beams"] += 1
        if abs(delta) < group["center_offset_deg"]:
            group["center_offset_deg"], group["center_candidate_m"] = abs(delta), distance
    supported = [g for g in groups if g["beams"] >= 3]
    candidate = min(supported, key=lambda g: g["center_offset_deg"]) if supported else None

    def compact(group):
        return {k: round(v, 3) if isinstance(v, float) else v for k, v in group.items()}

    return dict(
        diagnostic_only=True,
        range_group_gap_m=0.15,
        range_group_count=len(groups),
        range_groups=[compact(g) for g in groups[:4]],
        range_groups_truncated=len(groups) > 4,
        center_supported_candidate=compact(candidate) if candidate else None,
    )


def range_association(target, scan):
    """Keep the existing second-nearest rule; expose support before retuning it."""
    angle = math.radians((180.0 - float(target["angle"])) % 360.0)
    center = int(((angle - scan.angle_min + 2 * math.pi) % (2 * math.pi)) / scan.angle_increment)
    half = max(float(target["bbox_width"]) / 640.0 * 68.0 / 2.0 * 1.2, 3.0)
    window = int(math.radians(half) / abs(scan.angle_increment))
    values = []
    for offset in range(-window, window + 1):
        index = (center + offset) % len(scan.ranges)
        value = scan.ranges[index]
        if math.isfinite(value) and 0.35 < value < scan.range_max:
            values.append((value, index))
    if not values:
        return None, {"reason": "no_valid_range"}
    values.sort()
    distance, index = values[min(1, len(values) - 1)]
    # Range clusters are diagnostics only until an image-backed field test.
    first = values[0][0]
    support = sum(value <= first + 0.10 for value, _ in values)
    selected_angle = scan.angle_min + index * scan.angle_increment
    offset = math.degrees(
        math.atan2(math.sin(selected_angle - angle), math.cos(selected_angle - angle))
    )
    return distance, dict(
        reason="second_nearest",
        distance_m=round(distance, 3),
        valid_beams=len(values),
        near_cluster_support=support,
        selected_laser_angle_deg=round(math.degrees(selected_angle), 2),
        selected_center_offset_deg=round(offset, 2),
        bbox_width_fraction=round(float(target["bbox_width"]) / 640.0, 3),
        search_half_angle_deg=round(half, 2),
        **range_group_diagnostics(values, scan, angle),
    )
