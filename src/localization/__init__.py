"""Shared localization helpers; import onboard serial readers explicitly.

The laptop relay uses this package too, including on Windows without POSIX serial.
"""
import math

try:
    from time import monotonic
except ImportError:
    from monotonic import monotonic


def finite(value):
    return not (math.isnan(value) or math.isinf(value))


def stamp_fresh(stamp, now, timeout):
    return finite(stamp) and finite(now) and stamp > 0 and 0 <= now - stamp <= timeout
