#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run matched D455 VIO trials at 0 and 50 ms and save the raw-run index."""
import argparse
import json
from pathlib import Path

from recorded_schema import decode_record

from compare_camera_courses import record_trial, settings


def configurations():
    cases = [("circuit",1.5,False,800), ("circuit",2.0,False,825),
             ("circuit",2.5,True,960), ("circuit",2.5,True,960),
             ("technical-scaled",2.5,True,3350)]
    pairs = []
    for i,(course,speed,adaptive,frames) in enumerate(cases):
        pair = []
        for delay in ((0,50) if i%2 == 0 else (50,0)):
            config = settings(course,"d455")
            config.speed_m_per_s,config.adaptive,config.frames = speed,adaptive,frames
            config.command_delay_ms = delay
            pair.append(config)
        pairs.append(pair)
    return pairs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index",required=True,type=Path,help="new file for the matched run directory names")
    args = parser.parse_args()
    args.index.parent.mkdir(parents=True,exist_ok=True)
    with args.index.open("x") as stream:
        stream.write("[]\n")
    trials = []
    for pair_number,pair in enumerate(configurations(),1):
        for config in pair:
            print(f"Pair {pair_number}, {config.speed_m_per_s:g} m/s, delay {config.command_delay_ms} ms",flush=True)
            record_trial(config,args.index,trials)
            trial = trials[-1]
            trial.update(pair=pair_number,command_delay_ms=config.command_delay_ms)
            args.index.write_text(json.dumps(trials,indent=2)+"\n")
            # A driving failure is a result. An incomplete recording cannot form a pair.
            verification = Path(__file__).resolve().parents[1]/".local/runs"/trial["run"]/"verification.json"
            report = decode_record(verification.read_text())
            if "error" in report:
                raise RuntimeError(f"{verification}: {report['error']}")


if __name__ == "__main__":
    main()
