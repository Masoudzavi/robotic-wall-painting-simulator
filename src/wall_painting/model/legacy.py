"""Coursework DH models and the measured mapping to KUKA tool0."""

from functools import lru_cache

import numpy as np

from ..model_variants import get_variant
from .kuka import load_kuka


# The main/alternate twists are transcribed in model_variants.py from the 2024
# MATLAB files named there. Change only d6 to compare each controlled variant.
def legacy_dh(d6_m: float = 0.153, *, alternate_twists: bool = False) -> np.ndarray:
    """Return one of the recorded DH variants, in metres and radians."""
    if d6_m not in (0.153, 0.453):
        raise ValueError("Expected a recorded DH end offset of 0.153 or 0.453 metres")
    key = "alternate_twists" if alternate_twists else "report_153"
    table = get_variant(key).dh_si()
    table[-1, 2] = d6_m
    return table


SIGNS = np.array([-1., -1., -1., -1., 1., -1.])
OFFSETS_RAD = np.deg2rad([0., 0., 90., -180., 0., 0.])


def wrapped_joint_delta(delta_rad: np.ndarray) -> np.ndarray:
    """Reduce radians to their equivalent representatives in [-pi, pi)."""
    return (np.asarray(delta_rad, dtype=float) + np.pi) % (2 * np.pi) - np.pi


def legacy_to_kuka(q: np.ndarray) -> np.ndarray:
    """Map DH angles to equivalent KUKA angles, discarding turn count."""
    return wrapped_joint_delta(np.asarray(q, dtype=float) * SIGNS + OFFSETS_RAD)


def kuka_to_legacy(q: np.ndarray) -> np.ndarray:
    """Map KUKA angles to equivalent DH angles, discarding turn count."""
    return wrapped_joint_delta((np.asarray(q, dtype=float) - OFFSETS_RAD) * SIGNS)


@lru_cache(maxsize=1)
def coursework_joint_bounds() -> tuple[np.ndarray, np.ndarray]:
    """Convert mechanical intervals without wrapping their endpoints."""
    limits = load_kuka().position_limits_rad
    dh_limits = np.sort((limits - OFFSETS_RAD[:, None]) * SIGNS[:, None], axis=1)
    lower, upper = dh_limits.T
    lower.flags.writeable = False
    upper.flags.writeable = False
    return lower, upper
