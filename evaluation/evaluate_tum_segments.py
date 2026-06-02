#!/usr/bin/env python3
from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from evaluate_tum_metrics import (
    associate,
    compute_stats,
    compute_translational_rpe,
    horn_align,
    read_trajectory,
)


@dataclass(frozen=True)
class Segment:
    name: str
    start_index: int | None
    end_index: int | None
    start_stamp: float | None
    end_stamp: float | None


def parse_segment(text: str) -> Segment:
    parts = text.split(":")
    if len(parts) != 4:
        raise ValueError(
            "segments must use name:start:end:mode, for example early:0:540:index"
        )

    name, raw_start, raw_end, mode = parts
    if not name:
        raise ValueError("segment name is empty")
    if mode not in {"index", "stamp"}:
        raise ValueError("segment mode must be index or stamp")

    if mode == "index":
        start = int(raw_start) if raw_start else None
        end = int(raw_end) if raw_end else None
        return Segment(name, start, end, None, None)

    start_stamp = float(raw_start) if raw_start else None
    end_stamp = float(raw_end) if raw_end else None
    return Segment(name, None, None, start_stamp, end_stamp)


def select_indices(
    segment: Segment, estimated_stamps: list[float], match_indices: list[int]
) -> list[int]:
    selected: list[int] = []
    for output_index, estimated_index in enumerate(match_indices):
        stamp = estimated_stamps[estimated_index]
        if segment.start_index is not None and estimated_index < segment.start_index:
            continue
        if segment.end_index is not None and estimated_index >= segment.end_index:
            continue
        if segment.start_stamp is not None and stamp < segment.start_stamp:
            continue
        if segment.end_stamp is not None and stamp >= segment.end_stamp:
            continue
        selected.append(output_index)
    return selected


def format_float(value: float | None) -> str:
    if value is None or not np.isfinite(value):
        return "NA"
    return f"{value:.9f}"


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Evaluate TUM trajectory segments after one full-trajectory rigid alignment."
        )
    )
    parser.add_argument("--groundtruth", required=True)
    parser.add_argument("--estimated", required=True)
    parser.add_argument("--offset", type=float, default=0.0)
    parser.add_argument("--max-difference", type=float, default=0.02)
    parser.add_argument(
        "--segment",
        action="append",
        default=[],
        help="Segment as name:start:end:index or name:start:end:stamp.",
    )
    args = parser.parse_args()

    gt_data = read_trajectory(Path(args.groundtruth))
    estimated_data = read_trajectory(Path(args.estimated))
    if len(gt_data) < 2 or len(estimated_data) < 2:
        print("status\tinsufficient_input")
        return 3

    matches = associate(gt_data, estimated_data, args.offset, args.max_difference)
    if len(matches) < 2:
        print("status\tinsufficient_matches")
        return 4

    estimated_items = sorted(estimated_data.items())
    estimated_index_by_stamp = {stamp: index for index, (stamp, _) in enumerate(estimated_items)}
    estimated_stamps = [stamp for stamp, _ in estimated_items]
    match_estimated_indices = [estimated_index_by_stamp[estimated_stamp] for _, estimated_stamp in matches]

    gt_xyz = np.matrix(
        [[float(value) for value in gt_data[gt_stamp][0:3]] for gt_stamp, _ in matches]
    ).transpose()
    estimated_xyz = np.matrix(
        [
            [float(value) for value in estimated_data[estimated_stamp][0:3]]
            for _, estimated_stamp in matches
        ]
    ).transpose()

    rotation, _translation_scaled, _scaled_errors, translation, ate_errors, _scale = horn_align(
        estimated_xyz, gt_xyz
    )
    estimated_aligned_xyz = rotation * estimated_xyz + translation

    segments = [parse_segment(text) for text in args.segment]
    if not segments:
        segments = [
            Segment("full", None, None, None, None),
            Segment("early_0_540", 0, 540, None, None),
            Segment("late_from_540", 540, None, None, None),
        ]

    header = [
        "segment",
        "pose_pairs",
        "estimated_index_start",
        "estimated_index_end_exclusive",
        "stamp_start",
        "stamp_end",
        "ate_rmse",
        "ate_mean",
        "ate_median",
        "ate_max",
        "rpe_pairs",
        "rpe_rmse",
        "rpe_mean",
        "rpe_max",
    ]
    print("\t".join(header))

    for segment in segments:
        selected = select_indices(segment, estimated_stamps, match_estimated_indices)
        if len(selected) < 2:
            print(
                "\t".join(
                    [
                        segment.name,
                        str(len(selected)),
                        "NA",
                        "NA",
                        "NA",
                        "NA",
                        "NA",
                        "NA",
                        "NA",
                        "NA",
                        "0",
                        "NA",
                        "NA",
                        "NA",
                    ]
                )
            )
            continue

        segment_errors = ate_errors[selected]
        ate_stats = compute_stats(np.asarray(segment_errors, dtype=float))
        segment_gt = gt_xyz[:, selected]
        segment_estimated = estimated_aligned_xyz[:, selected]
        rpe_pairs, rpe_stats = compute_translational_rpe(segment_gt, segment_estimated)
        selected_estimated_indices = [match_estimated_indices[index] for index in selected]
        selected_stamps = [estimated_stamps[index] for index in selected_estimated_indices]

        print(
            "\t".join(
                [
                    segment.name,
                    str(len(selected)),
                    str(min(selected_estimated_indices)),
                    str(max(selected_estimated_indices) + 1),
                    f"{min(selected_stamps):.6f}",
                    f"{max(selected_stamps):.6f}",
                    format_float(ate_stats["rmse"]),
                    format_float(ate_stats["mean"]),
                    format_float(ate_stats["median"]),
                    format_float(ate_stats["max"]),
                    str(rpe_pairs),
                    format_float(rpe_stats["rmse"] if rpe_stats else None),
                    format_float(rpe_stats["mean"] if rpe_stats else None),
                    format_float(rpe_stats["max"] if rpe_stats else None),
                ]
            )
        )

    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"status\terror: {exc}", file=sys.stderr)
        sys.exit(5)
