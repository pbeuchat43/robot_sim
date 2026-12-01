# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compatibility name for the installed cone_policy.policy module."""
import sys

from _installed_policy import installed_module

sys.modules[__name__] = installed_module("policy")
