#!/usr/bin/env python3
"""Execute actual sauvc_full function bodies against a disarmed recorder.

This isolates planner sequencing without importing ROS or calling any hardware.
Only mission AST definitions/constant assignments are loaded; imported navigation
and acquisition functions are controlled dependencies. It is not a ROS integration
test. --expect-fixed makes a later implementation fail this probe while it still
admits acquisition after navigation was unconfirmed or abandoned.
"""

from __future__ import annotations

import argparse
import ast
import contextlib
import json
from pathlib import Path
from types import SimpleNamespace


class TaskAbandoned(RuntimeError):
    pass


def definitions(path: Path, namespace: dict) -> None:
    tree = ast.parse(path.read_text(), filename=str(path))
    permitted = (ast.Assign, ast.AnnAssign, ast.FunctionDef, ast.ClassDef)
    tree.body = [node for node in tree.body if isinstance(node, permitted)]
    exec(compile(ast.fix_missing_locations(tree), str(path), "exec"), namespace)


class Recorder:
    def __init__(self, abandon_navigation: bool):
        self.abandon_navigation = abandon_navigation
        self.calls = []
        self.notes = []

    @contextlib.contextmanager
    def task(self, name, deadline_s=None):
        self.calls.append("task:" + name)
        if name == "navigation" and self.abandon_navigation:
            raise TaskAbandoned(name)
        yield

    def worth_attempting(self, name, **kwargs):
        return SimpleNamespace(attempt=True)

    def note(self, name, message, success=True):
        self.notes.append({"task": name, "message": message, "success": success})

    def __getattr__(self, name):
        def call(*args, **kwargs):
            self.calls.append(name)
            return True
        return call


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, required=True)
    parser.add_argument("--expect-fixed", action="store_true")
    args = parser.parse_args()
    missions = args.repo / "src/mongla_planner/mongla_planner/missions"
    env = {"TaskAbandoned": TaskAbandoned}
    definitions(missions / "competition_config.py", env)
    env["sauvc_navigation"] = SimpleNamespace(navigate=lambda *_: False)
    env["sauvc_target_acquisition"] = SimpleNamespace(
        acquire=lambda recorder, *_: recorder.calls.append("acquire_called")
    )
    definitions(missions / "sauvc_full.py", env)
    # Isolate the prerequisite under review, independent of optional flare policy.
    env["SAUVC_FLARES_ENABLED"] = False
    outcomes = []
    for abandon in (False, True):
        recorder = Recorder(abandon)
        env["run"](recorder)
        outcomes.append({
            "navigation": "abandoned" if abandon else "returned_false",
            "acquisition_admitted": "acquire_called" in recorder.calls,
            "cleanup_ends_disarmed": recorder.calls[-1] == "disarm",
            "navigation_note": next(
                note for note in recorder.notes if note["task"] == "navigation"
            ),
        })
    print(json.dumps({"source": str(missions / "sauvc_full.py"),
                      "results": outcomes}, indent=2))
    return int(args.expect_fixed and any(x["acquisition_admitted"] for x in outcomes))


if __name__ == "__main__":
    raise SystemExit(main())
