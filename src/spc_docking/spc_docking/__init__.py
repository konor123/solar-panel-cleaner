"""Dock-relative geometry and entry safety evaluation."""

from .dock_geometry import (
    DockEntryDecision,
    evaluate_dock_entry,
    projected_contact_error_mm,
    projected_tag_px,
    tof1_to_dock_geometry_mm,
)

__all__ = [
    "DockEntryDecision",
    "evaluate_dock_entry",
    "projected_contact_error_mm",
    "projected_tag_px",
    "tof1_to_dock_geometry_mm",
]
