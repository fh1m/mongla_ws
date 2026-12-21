"""Exact integer identities at actuator boundaries; never round a channel."""
import math


def channel_number(value, *, low=None, high=None, name='channel'):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{name} must be a finite integer: {value!r}') from exc
    if not math.isfinite(number) or not number.is_integer():
        raise ValueError(f'{name} must be a finite integer: {value!r}')
    if ((low is not None and number < low)
            or (high is not None and number > high)):
        raise ValueError(f'{name} {value!r} out of range {low}..{high}')
    return int(number)
