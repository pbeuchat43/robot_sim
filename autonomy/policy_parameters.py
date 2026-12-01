# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Shared startup parameters and Isaac run archive selection."""
import hashlib
import json
import os
from pathlib import Path
import sys

from recorded_schema import replay_profile_path
from _installed_policy import bootstrap
bootstrap()
from cone_policy.policy_parameters import (
    DEFAULT_FILE, PARAMETER_BYTES, PARAMETER_FILE, PARAMS, PROFILE_ENV, load_parameters,
)

PRE_STUDY_DEFAULTS = Path(__file__).resolve().parent / "profiles" / "pre-study-defaults.toml"


def recorded_parameter_file(run, setup):
    """Older runs without a parameter snapshot retain their pre-study fallback."""
    expected = setup.get("policy_parameters_sha256")
    if expected is None:
        return PRE_STUDY_DEFAULTS
    profile = (Path(run) / "policy_parameters.toml").resolve()
    if hashlib.sha256(profile.read_bytes()).hexdigest() != expected:
        raise ValueError(f"Recorded policy parameters do not match setup.json in {run}")
    return profile


def select_recorded_profile_for_cli(run):
    """Enter a standalone scorer with its recorded startup parameters when needed."""
    setup = json.loads((Path(run) / "setup.json").read_text())
    profile = replay_profile_path(recorded_parameter_file(run, setup))
    if profile.read_bytes() != PARAMETER_BYTES:
        os.execve(sys.executable, [sys.executable, *sys.argv], dict(os.environ, **{PROFILE_ENV: str(profile)}))
