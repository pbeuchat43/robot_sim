#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Count independent stereo feature matches in the D455 qualification recordings."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from stereo_recording import read_pair


def counts(left, right):
    # Match the 140-row exclusion used by both archived 640 x 480 estimator runs.
    left, right = left[:340], right[:340]
    points = cv2.goodFeaturesToTrack(left, 750, 0.015, 7, blockSize=5)
    if points is None:
        return 0, 0, 0
    # Relative corner quality alone admits one-level render noise on a flat field.
    kernel = np.ones((9, 9), np.uint8)
    contrast = cv2.dilate(left, kernel) - cv2.erode(left, kernel)
    x, y = points[:, 0].round().astype(int).T
    points = points[contrast[y, x] >= 16]
    if len(points) == 0:
        return 0, 0, 0
    flow = dict(winSize=(21, 21), maxLevel=3)
    matched, ok, _ = cv2.calcOpticalFlowPyrLK(left, right, points, None, **flow)
    reverse, back_ok, _ = cv2.calcOpticalFlowPyrLK(right, left, matched, None, **flow)
    diff = points[:, 0] - matched[:, 0]
    consistent = (ok[:, 0].astype(bool) & back_ok[:, 0].astype(bool)
                  & (np.linalg.norm(reverse[:, 0] - points[:, 0], axis=1) <= 0.5)
                  & (np.abs(diff[:, 1]) <= 0.75))
    return (len(points), int(np.count_nonzero(consistent & (diff[:, 0] >= 2.0))),
            int(np.count_nonzero(consistent & (diff[:, 0] >= 4.0))))


def summarize(folder, frames):
    setup = json.loads((folder / "setup.json").read_text())
    if setup["settings"]["camera_model"] != "d455" or frames > setup["settings"]["frames"]:
        raise ValueError("Expected a D455 recording with the requested number of frames")
    rows = np.array([counts(*read_pair(folder / "stereo", seq, width=640, height=480))
                     for seq in range(1, frames + 1)])
    return dict(recording=folder.name, frames=frames,
                min=np.min(rows, axis=0).tolist(), median=np.median(rows, axis=0).tolist(),
                max=np.max(rows, axis=0).tolist(), frames_without_4px_match=int(sum(rows[:, 2] == 0)),
                first_frame=rows[0].tolist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", type=Path, nargs="+")
    parser.add_argument("--frames", type=int, default=160)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be positive")
    cv2.setNumThreads(1)
    print(json.dumps(dict(opencv=cv2.__version__, columns=["corners", "matches_disparity_ge_2px",
                     "matches_disparity_ge_4px"], results=[summarize(p, args.frames) for p in args.recordings]),
                     indent=2))


if __name__ == "__main__":
    main()
