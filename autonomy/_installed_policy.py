# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Resolve the same installed cone_policy for Isaac, ROS and standalone study scripts."""
from importlib import import_module
from pathlib import Path
import sys


# Pin this process to one wheel even if a later install switches the symlink.
_LOCAL_INSTALL = (Path(__file__).resolve().parents[1] / ".local" / "policy").resolve()


def bootstrap():
    """Prefer this simulator checkout's install, otherwise use the interpreter's."""
    if _LOCAL_INSTALL.is_dir() and str(_LOCAL_INSTALL) not in sys.path:
        sys.path.insert(0, str(_LOCAL_INSTALL))


def installed_module(name):
    bootstrap()
    try:
        return import_module(f"cone_policy.{name}")
    except ModuleNotFoundError as exc:
        if exc.name == "cone_policy":
            raise ModuleNotFoundError("Install cone_policy with robot_sim/setup/install_policy.sh") from exc
        raise


def package_directory():
    """The location of the code actually in use, including for source provenance."""
    bootstrap()
    return Path(import_module("cone_policy").__path__[0]).resolve()


def policy_source(path=None):
    """Map the historical Isaac policy filename to the implementation being executed."""
    legacy_path = Path(__file__).with_name("policy.py")
    if path is None or Path(path).resolve() == legacy_path:
        return package_directory() / "policy.py"
    return Path(path).resolve()
