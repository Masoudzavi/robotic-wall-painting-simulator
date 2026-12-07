"""Explicit, non-calibrated coursework parameter variants (SI units).

These variants are source transcriptions, NOT vendor-certified KUKA models.
Never interchange twists or d6 values without recording the variant name.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ModelVariant:
    key: str
    source: str
    a_mm: tuple[float, ...]
    alpha_deg: tuple[float, ...]
    d_mm: tuple[float, ...]
    note: str

    def dh_si(self):
        """Standard DH rows [a metres, alpha radians, d metres, theta offset radians]."""
        return np.column_stack(
            (
                np.asarray(self.a_mm) / 1000,
                np.deg2rad(self.alpha_deg),
                np.asarray(self.d_mm) / 1000,
                np.zeros(6),
            )
        )


BASE_A = (175, 1290, 50, 0, 0, 0)
BASE_ALPHA = (90, 0, 90, -90, 90, 0)
VARIANTS = {
    "course_453": ModelVariant(
        "course_453",
        "2024 live scripts: Fwd @ Work space rev 7.mlx / Path Planning scripts",
        BASE_A,
        BASE_ALPHA,
        (575, 0, 0, 1635, 0, 453),
        "Default educational mathematical chain; uncalibrated.",
    ),
    "report_153": ModelVariant(
        "report_153",
        "Matlab Final+.docx main DH table",
        BASE_A,
        BASE_ALPHA,
        (575, 0, 0, 1635, 0, 153),
        "Alternative final-link offset in compiled report; do not silently substitute.",
    ),
    "alternate_twists": ModelVariant(
        "alternate_twists",
        "matrix formation LR.mlx",
        BASE_A,
        (-90, 0, 90, 90, -90, 0),
        (575, 0, 0, 1635, 0, 453),
        "Alternate twist signs used in an original working script; model equivalence unverified.",
    ),
}


def get_variant(key="course_453") -> ModelVariant:
    if key not in VARIANTS:
        raise ValueError(f"Unknown variant {key}; choices: {sorted(VARIANTS)}")
    return VARIANTS[key]
