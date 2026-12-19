"""Exceptions. Catch ``ArmError`` for any error this package raises on purpose."""


class ArmError(Exception):
    """Base class."""


class ConfigError(ArmError):
    """The arm YAML is invalid. Raised when it is loaded, never in the loop."""


class CommandError(ArmError):
    """A command was rejected (unknown joint, not finite, outside its limits).

    Nothing was sent; the arm keeps its previous goal.
    """


class StateError(ArmError):
    """The call does not fit the current state (not connected, torque off, ...)."""


class FaultError(ArmError):
    """A fault was detected. Torque off was attempted on every joint and the
    fault is latched: nothing moves until ``disconnect()`` and ``connect()``.
    """


class BusError(ArmError):
    """The motor bus failed (adapter missing, a call returned an error)."""
