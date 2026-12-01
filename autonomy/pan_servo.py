# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Shared servo model and compatibility with Isaac's archived pan geometry."""
import tomllib

from policy_parameters import recorded_parameter_file
from cone_policy.pan_servo import (
    PAN_LIMIT_RAD, PAN_PIVOT_M, PAN_RATE_RAD_PER_S, PanServo, pan_enabled, panned_transform,
)


def recorded_pan_enabled(settings):
    """Archives predating shared search enabled the shaft only for nonfixed rules."""
    return settings.get("pan_enabled", settings.get("pan_rule", "fixed") != "fixed")


def recorded_pan_pivot(run, setup):
    """Recover the physical shaft used to render an archived capture."""
    if setup.get("policy_parameters_sha256") is None:
        # The original renderer panned about the neutral stereo midpoint.
        return (-.080, 0., .340)
    with recorded_parameter_file(run, setup).open("rb") as stream:
        return tuple(tomllib.load(stream)["pan"]["pivot_xyz_m"])
