#!/usr/bin/env python3

import argparse
import csv
import math
import os
import sys


def expand_path(path):
    return os.path.abspath(os.path.expandvars(os.path.expanduser(path)))


def as_float(row, key, default=0.0):
    value = row.get(key, "")
    if value == "":
        return default
    return float(value)


def wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quaternion_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def heading_from_row(row):
    if row.get("heading", ""):
        return as_float(row, "heading")
    if row.get("yaw", ""):
        return as_float(row, "yaw")
    if all(row.get(key, "") for key in ("qx", "qy", "qz", "qw")):
        return quaternion_yaw(
            as_float(row, "qx"),
            as_float(row, "qy"),
            as_float(row, "qz"),
            as_float(row, "qw", 1.0),
        )
    return 0.0


def has_position(row):
    return all(row.get(key, "") != "" for key in ("x", "y", "z"))


def point_from_row(row):
    return (as_float(row, "x"), as_float(row, "y"), as_float(row, "z"))


def set_row_point(row, point):
    row["x"] = "%.6f" % point[0]
    row["y"] = "%.6f" % point[1]
    row["z"] = "%.6f" % point[2]


def distance(a, b):
    return math.sqrt(
        (a[0] - b[0]) * (a[0] - b[0])
        + (a[1] - b[1]) * (a[1] - b[1])
        + (a[2] - b[2]) * (a[2] - b[2])
    )


def path_length(rows):
    if len(rows) < 2:
        return 0.0
    total = 0.0
    previous = point_from_row(rows[0])
    for row in rows[1:]:
        current = point_from_row(row)
        total += distance(previous, current)
        previous = current
    return total


def remove_stationary_samples(rows, min_distance):
    if len(rows) <= 2 or min_distance <= 0.0:
        return [dict(row) for row in rows]

    kept = [dict(rows[0])]
    last_kept_point = point_from_row(rows[0])

    for row in rows[1:]:
        current_point = point_from_row(row)
        if distance(last_kept_point, current_point) >= min_distance:
            kept.append(dict(row))
            last_kept_point = current_point

    final_point = point_from_row(rows[-1])
    if distance(point_from_row(kept[-1]), final_point) > 1e-6:
        kept.append(dict(rows[-1]))

    return kept


def distance_point_to_segment(point, start, end):
    segment = (end[0] - start[0], end[1] - start[1], end[2] - start[2])
    length_sq = segment[0] * segment[0] + segment[1] * segment[1] + segment[2] * segment[2]
    if length_sq <= 1e-12:
        return distance(point, start)

    t = (
        (point[0] - start[0]) * segment[0]
        + (point[1] - start[1]) * segment[1]
        + (point[2] - start[2]) * segment[2]
    ) / length_sq
    t = max(0.0, min(1.0, t))
    projection = (
        start[0] + t * segment[0],
        start[1] + t * segment[1],
        start[2] + t * segment[2],
    )
    return distance(point, projection)


def simplify_rows(rows, tolerance):
    if len(rows) <= 2 or tolerance <= 0.0:
        return [dict(row) for row in rows]

    points = [point_from_row(row) for row in rows]
    keep = {0, len(rows) - 1}
    stack = [(0, len(rows) - 1)]

    while stack:
        start_index, end_index = stack.pop()
        if end_index <= start_index + 1:
            continue

        start = points[start_index]
        end = points[end_index]
        max_distance = -1.0
        max_index = None

        for index in range(start_index + 1, end_index):
            candidate_distance = distance_point_to_segment(points[index], start, end)
            if candidate_distance > max_distance:
                max_distance = candidate_distance
                max_index = index

        if max_index is not None and max_distance > tolerance:
            keep.add(max_index)
            stack.append((start_index, max_index))
            stack.append((max_index, end_index))

    return [dict(rows[index]) for index in sorted(keep)]


def smooth_rows(rows, window_size, passes):
    if len(rows) <= 2 or window_size < 3 or passes <= 0:
        return [dict(row) for row in rows]

    if window_size % 2 == 0:
        window_size += 1

    result = [dict(row) for row in rows]
    radius = window_size // 2

    for _ in range(passes):
        source = [dict(row) for row in result]
        for index in range(1, len(source) - 1):
            start = max(0, index - radius)
            end = min(len(source), index + radius + 1)
            count = float(end - start)
            avg = [0.0, 0.0, 0.0]
            for sample_index in range(start, end):
                point = point_from_row(source[sample_index])
                avg[0] += point[0]
                avg[1] += point[1]
                avg[2] += point[2]
            set_row_point(result[index], (avg[0] / count, avg[1] / count, avg[2] / count))

    return result


def set_path_heading(rows):
    if len(rows) < 2:
        return [dict(row) for row in rows]

    result = [dict(row) for row in rows]
    headings = []

    for index, row in enumerate(result):
        if index == 0:
            source = point_from_row(result[index])
            target = point_from_row(result[index + 1])
        elif index == len(result) - 1:
            source = point_from_row(result[index - 1])
            target = point_from_row(result[index])
        else:
            source = point_from_row(result[index - 1])
            target = point_from_row(result[index + 1])

        dx = target[0] - source[0]
        dy = target[1] - source[1]
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            headings.append(heading_from_row(row))
        else:
            headings.append(math.atan2(dy, dx))

    for row, heading in zip(result, headings):
        heading = wrap_pi(heading)
        if "heading" in row:
            row["heading"] = "%.6f" % heading
        elif "yaw" in row:
            row["yaw"] = "%.6f" % heading
        else:
            row["heading"] = "%.6f" % heading

    return result


def interpolate_angle(start, end, ratio):
    return wrap_pi(start + wrap_pi(end - start) * ratio)


def interpolate_row(start, end, ratio):
    row = dict(start)
    start_point = point_from_row(start)
    end_point = point_from_row(end)
    set_row_point(
        row,
        (
            start_point[0] + (end_point[0] - start_point[0]) * ratio,
            start_point[1] + (end_point[1] - start_point[1]) * ratio,
            start_point[2] + (end_point[2] - start_point[2]) * ratio,
        ),
    )

    for key in ("ros_time", "wall_time"):
        if start.get(key, "") and end.get(key, ""):
            value = as_float(start, key) + (as_float(end, key) - as_float(start, key)) * ratio
            row[key] = "%.6f" % value

    for key in ("heading", "yaw", "roll", "pitch"):
        if start.get(key, "") and end.get(key, ""):
            row[key] = "%.6f" % interpolate_angle(
                as_float(start, key), as_float(end, key), ratio
            )

    return row


def resample_rows(rows, max_distance):
    if len(rows) <= 1 or max_distance <= 0.0:
        return [dict(row) for row in rows]

    result = [dict(rows[0])]
    for index in range(1, len(rows)):
        start = rows[index - 1]
        end = rows[index]
        segment_distance = distance(point_from_row(start), point_from_row(end))
        if segment_distance <= 1e-9:
            continue

        steps = max(1, int(math.ceil(segment_distance / max_distance)))
        for step in range(1, steps):
            result.append(interpolate_row(start, end, float(step) / float(steps)))
        result.append(dict(end))

    return result


def retime_rows(rows, speed_mps):
    if len(rows) < 2 or speed_mps <= 0.0:
        return [dict(row) for row in rows]

    result = [dict(row) for row in rows]
    ros_start = as_float(result[0], "ros_time", 0.0)
    wall_start = as_float(result[0], "wall_time", ros_start)
    elapsed = 0.0

    result[0]["ros_time"] = "%.6f" % ros_start
    result[0]["wall_time"] = "%.6f" % wall_start

    previous_point = point_from_row(result[0])
    for row in result[1:]:
        current_point = point_from_row(row)
        elapsed += distance(previous_point, current_point) / speed_mps
        row["ros_time"] = "%.6f" % (ros_start + elapsed)
        row["wall_time"] = "%.6f" % (wall_start + elapsed)
        previous_point = current_point

    return result


def filter_record_rows(
    rows,
    min_distance=0.25,
    simplify_tolerance=0.10,
    max_distance=0.50,
    smoothing_window=3,
    smoothing_passes=1,
    retime=True,
    speed_mps=0.5,
    heading_mode="preserve",
):
    positioned_rows = [dict(row) for row in rows if has_position(row)]
    if not positioned_rows:
        return [], {
            "input_rows": len(rows),
            "output_rows": 0,
            "input_distance_m": 0.0,
            "output_distance_m": 0.0,
        }

    input_distance = path_length(positioned_rows)
    filtered = remove_stationary_samples(positioned_rows, min_distance)
    filtered = smooth_rows(filtered, int(smoothing_window), int(smoothing_passes))
    filtered = simplify_rows(filtered, simplify_tolerance)
    filtered = resample_rows(filtered, max_distance)

    if heading_mode == "path":
        filtered = set_path_heading(filtered)

    if retime:
        filtered = retime_rows(filtered, speed_mps)

    output_distance = path_length(filtered)
    return filtered, {
        "input_rows": len(rows),
        "positioned_rows": len(positioned_rows),
        "output_rows": len(filtered),
        "input_distance_m": input_distance,
        "output_distance_m": output_distance,
        "min_distance_m": min_distance,
        "simplify_tolerance_m": simplify_tolerance,
        "max_distance_m": max_distance,
        "smoothing_window": int(smoothing_window),
        "smoothing_passes": int(smoothing_passes),
        "retimed": bool(retime),
        "speed_mps": speed_mps,
        "heading_mode": heading_mode,
    }


def read_csv(path):
    with open(path, "r", newline="") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
        return reader.fieldnames or [], rows


def write_csv(path, fieldnames, rows):
    output_fieldnames = list(fieldnames)
    for row in rows:
        for key in row.keys():
            if key not in output_fieldnames:
                output_fieldnames.append(key)

    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=output_fieldnames, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="Filter and retime recorded MRS flight CSV positions."
    )
    parser.add_argument("--input", required=True, help="Input recorded CSV, usually tf_pose.csv")
    parser.add_argument("--output", required=True, help="Output filtered CSV")
    parser.add_argument(
        "--min-distance",
        type=float,
        default=0.25,
        help="Drop samples until the UAV moved at least this many meters.",
    )
    parser.add_argument(
        "--simplify-tolerance",
        type=float,
        default=0.10,
        help="Ramer-Douglas-Peucker path tolerance in meters. Use 0 to disable.",
    )
    parser.add_argument(
        "--max-distance",
        type=float,
        default=0.50,
        help="Insert intermediate points so output segments stay below this length. Use 0 to disable.",
    )
    parser.add_argument(
        "--smoothing-window",
        type=int,
        default=3,
        help="Odd moving-average window for x/y/z smoothing. Use 1 to disable.",
    )
    parser.add_argument(
        "--smoothing-passes",
        type=int,
        default=1,
        help="Number of smoothing passes.",
    )
    parser.add_argument(
        "--retime",
        dest="retime",
        action="store_true",
        default=True,
        help="Rewrite timestamps from path length and speed.",
    )
    parser.add_argument(
        "--no-retime",
        dest="retime",
        action="store_false",
        help="Keep original timestamps. This preserves recorded pauses.",
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=0.5,
        help="Nominal replay speed in meters per second when retiming.",
    )
    parser.add_argument(
        "--heading-mode",
        choices=("preserve", "path"),
        default="preserve",
        help="Preserve recorded yaw/heading or recompute heading from path direction.",
    )
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    fieldnames, rows = read_csv(expand_path(args.input))
    filtered, stats = filter_record_rows(
        rows,
        min_distance=args.min_distance,
        simplify_tolerance=args.simplify_tolerance,
        max_distance=args.max_distance,
        smoothing_window=args.smoothing_window,
        smoothing_passes=args.smoothing_passes,
        retime=args.retime,
        speed_mps=args.speed,
        heading_mode=args.heading_mode,
    )
    write_csv(expand_path(args.output), fieldnames, filtered)
    print(
        "Filtered {input_rows} rows -> {output_rows} rows, "
        "distance {input_distance_m:.2f} m -> {output_distance_m:.2f} m, "
        "retime={retimed}, speed={speed_mps:.2f} m/s".format(**stats)
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
