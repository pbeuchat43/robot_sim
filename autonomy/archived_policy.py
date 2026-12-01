# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Load a frozen study implementation against the current recording vocabulary."""
import ast
import gzip
import sys
from types import ModuleType

from recorded_schema import current_name


def load_archived_module(path, name):
    """Keep the snapshot on disk and its hash intact while adapting field spellings."""
    source = path.read_bytes()
    if path.suffix == ".gz":
        source = gzip.decompress(source)
    tree = ast.parse(source, filename=str(path))
    # In the frozen planners the only field named id belongs to the cone
    # filter dataclass. Other frozen modules (e.g. reposition) keep their IDs.
    cone_planner = any(isinstance(node, ast.ClassDef) and node.name == "Track" for node in tree.body)
    planner_names = {"Track": "ConeEstimate", "id": "cone_id", "hits": "observation_count",
                     "next_id": "next_cone_id",
                     "tracking": "cone_estimation", "TRACKING": "CONE_ESTIMATION"} if cone_planner else {}

    def identifier(name):
        return planner_names.get(name) or current_name(name)

    for node in ast.walk(tree):
        if isinstance(node, ast.ClassDef):
            node.name = identifier(node.name)
        elif isinstance(node, ast.Name):
            node.id = identifier(node.id)
        elif isinstance(node, ast.Attribute):
            node.attr = identifier(node.attr)
        elif isinstance(node, (ast.arg, ast.keyword)) and node.arg is not None:
            node.arg = identifier(node.arg)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and node.value.isidentifier():
            node.value = identifier(node.value)

    module = ModuleType(name)
    module.__file__ = str(path)
    module.__package__ = name.rpartition(".")[0]
    sys.modules[name] = module  # Dataclass decorators resolve their declaring module.
    exec(compile(tree, str(path), "exec"), module.__dict__)
    return module
