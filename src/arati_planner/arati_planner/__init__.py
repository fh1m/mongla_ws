"""arati_planner -- Arati mission planner.

Public surface (re-exported for ergonomic imports):
  AratiClient    -- blocking Python API over /arati/move
  AratiMission   -- human-readable mission DSL wrapping AratiClient
  MoveRejected    -- raised when the action server REJECTs a goal
  MoveFailed      -- raised when the goal completes with success=False
  MoveTimeout     -- raised (a MoveFailed) when the client's own deadline
                     elapses before the server returns -- bounds a wedged server

Submodules:
  client          -- AratiClient implementation
  arati_dsl      -- AratiMission + arati.vision sub-namespace
  cli             -- `arati` argparse CLI (auto-built from COMMANDS)
  mission         -- `mission` runner that dispatches into missions/<name>.run
  missions/       -- one Python file per mission (run(arati, log) entry)

Why this package exists
-----------------------
`arati_manager` owns the action SERVER and the manager node lifecycle
(MAVLink + sensors + dispatcher). Everything that talks TO the server
lives here -- separating "the AUV is running" from "what should it do"
keeps imports one-way and lets us swap planners without touching the
manager.
"""
import contextlib

# Refuses a release that is not the active one (B-153). Tools that run this
# package from source alone have no runtime beside it; the refusal is a
# SystemExit, which this does not catch.
with contextlib.suppress(ModuleNotFoundError):
    import arati_runtime  # noqa: F401

from .client     import AratiClient, MoveFailed, MoveRejected, MoveTimeout
from .arati_dsl import AratiMission

__all__ = ['AratiClient', 'AratiMission', 'MoveFailed', 'MoveRejected',
           'MoveTimeout']
