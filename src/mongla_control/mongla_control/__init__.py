"""mongla_control -- the verbs, and the boundary to the SROT board.

Public surface:
  Mongla           -- serialised, high-level command facade (the host verbs)
  COMMANDS         -- single source of truth for /mongla/move commands
  fields_for       -- pull kwargs from a Move.Goal for COMMANDS dispatch
  MovementError    -- a verb that cannot do what it was asked; NotArmedError

The board driver is `mongla_control.fc.srot_fc.SrotFC`.
"""

from .commands     import COMMANDS, fields_for
from .errors       import MovementError, NotArmedError


def __getattr__(name):
    # Low-level serial tools do not need generated ROS action messages.
    # Keep the public facade import while loading that dependency only on use.
    if name == 'Mongla':
        from .mongla import Mongla
        globals()[name] = Mongla
        return Mongla
    raise AttributeError(f'module {__name__!r} has no attribute {name!r}')

__all__ = [
    'COMMANDS', 'fields_for', 'Mongla',
    'MovementError', 'NotArmedError',
]
