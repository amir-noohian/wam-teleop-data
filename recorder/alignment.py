#!/usr/bin/env python3
"""Build causal alignment indexes for a recorded episode."""

import argparse
from bisect import bisect_right
import csv
from heapq import merge
from itertools import groupby
import json
from operator import itemgetter
from pathlib import Path
from tempfile import TemporaryDirectory


FORMAT_VERSION = 2


def frame_matches(frame_times, state_times, limit_ns):
    for frame_time in frame_times:
        state_row = bisect_right(state_times, frame_time) - 1
        if state_row < 0 or frame_time - state_times[state_row] > limit_ns:
            yield None, None
        else:
            yield state_row, state_times[state_row] - frame_time


def observation_timeline(frame_times, state_times):
    frames = ((stamp, 0, row) for row, stamp in enumerate(frame_times))
    states = ((stamp, 1, row) for row, stamp in enumerate(state_times))
    latest = [None, None]
    for stamp, observations in groupby(merge(frames, states), key=itemgetter(0)):
        for _, stream, row in observations:
            latest[stream] = row
        yield stamp, *latest


def write_alignment(directory, frame_times, state_times, metadata):
    camera = metadata["camera"]
    matches = list(frame_matches(frame_times, state_times, camera["match_limit_ns"]))
    ages = [-offset for _, offset in matches if offset is not None]
    metadata["format_version"] = FORMAT_VERSION
    camera["matched_frames"] = len(ages)
    camera["max_match_skew_ns"] = max(ages, default=None)

    with TemporaryDirectory(dir=directory) as temporary:
        staging = Path(temporary)
        with (staging / "frame_state.csv").open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(("frame_row", "state_row", "state_minus_frame_ns"))
            writer.writerows((frame_row, *match) for frame_row, match in enumerate(matches))
        with (staging / "timeline.csv").open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(("t_ns", "frame_row", "state_row"))
            writer.writerows(observation_timeline(frame_times, state_times))
        (staging / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")

        for name in ("frame_state.csv", "timeline.csv", "metadata.json"):
            (staging / name).replace(directory / name)

    return len(ages)


def read_timestamps(path, *, allow_empty=False):
    with path.open(newline="") as source:
        stamps = [int(row["t_ns"]) for row in csv.DictReader(source)]
    if (not stamps and not allow_empty) or any(a > b for a, b in zip(stamps, stamps[1:])):
        raise ValueError(f"{path} needs at least one timestamp in nondecreasing order")
    return stamps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path, help="saved episode directory to realign")
    args = parser.parse_args()
    try:
        metadata = json.loads((args.episode / "metadata.json").read_text())
        if metadata["format_version"] not in (1, FORMAT_VERSION):
            raise ValueError("unsupported episode format version")
        camera_enabled = metadata["camera"].get("enabled", True)
        frame_times = read_timestamps(args.episode / "frames.csv", allow_empty=not camera_enabled)
        state_times = read_timestamps(args.episode / "state.csv")
        matched = write_alignment(args.episode, frame_times, state_times, metadata)
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Could not align episode: {error}\n")
    if camera_enabled:
        print(f"Aligned {args.episode} with {matched}/{len(frame_times)} camera frames matched.")
    else:
        print(f"Indexed {len(state_times)} state samples in {args.episode}.")


if __name__ == "__main__":
    main()
