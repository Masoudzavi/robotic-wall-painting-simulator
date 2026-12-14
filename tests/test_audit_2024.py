import json
from pathlib import Path

import numpy as np
import pytest

from wall_painting.audit_2024 import waypoint_errors_m


def test_2024_joint_waypoints_miss_their_separate_cartesian_targets():
    errors = waypoint_errors_m()
    assert tuple(errors) == ("A", "S", "B", "O", "C", "H")
    assert min(errors.values()) == pytest.approx(0.65, abs=0.01)
    assert max(errors.values()) == pytest.approx(2.39, abs=0.01)
    assert np.all(np.isfinite(list(errors.values())))


def test_errata_uses_reproduced_baseline_and_waypoint_errors():
    docs = Path(__file__).resolve().parents[1] / "docs"
    report = json.loads((docs / "data/baseline_v1.json").read_text(encoding="utf-8"))
    errata = (docs / "errata.md").read_text(encoding="utf-8")
    assert f"{report['samples_through_wall']}/{report['sample_count']}" in errata
    assert f"{report['worst_wall_penetration_m']:.2f} m" in errata
    assert f"{report['samples_within_30_deg']} samples within 30°" in errata
    errors = waypoint_errors_m()
    assert f"{min(errors.values()):.2f}–{max(errors.values()):.2f} m" in errata
