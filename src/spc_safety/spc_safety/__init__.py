"""Safety gating, P0 prerequisites, and stopping-margin checks."""

from .safety_gate import (
    DriveCommandEnvelope,
    P0Flags,
    RunMode,
    SafetyDecision,
    SafetyGate,
    SafetyStateCode,
    TofChannelConfig,
    TofReading,
    TofStatus,
    is_stopping_margin_sufficient,
    worst_case_stopping_distance_m,
)

__all__ = [
    "DriveCommandEnvelope",
    "P0Flags",
    "RunMode",
    "SafetyDecision",
    "SafetyGate",
    "SafetyStateCode",
    "TofChannelConfig",
    "TofReading",
    "TofStatus",
    "is_stopping_margin_sufficient",
    "worst_case_stopping_distance_m",
]
