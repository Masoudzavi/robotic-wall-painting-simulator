# Contributing to the learning project

Thank you for helping robotics and mechatronics students learn from reproducible code.

## Good contributions

- Clearer explanations, verified diagrams, typo corrections, accessible visualizations.
- Reproducible bug reports, numerical tests, or independently validated improvements to educational algorithms.
- Coursework-style exercises that explicitly separate simulated results from physical robot performance.

## Start with an issue

Explain the problem, expected behavior, actual behavior, minimal runnable example, and Python version. For technical features, describe the evidence and assumptions. For significant changes, open an issue before rewriting architecture.

## Local workflow

```bash
python -m pip install -e ".[dev]"
python -m pytest
python -m wall_painting.release --out docs
```

Submit a focused pull request with tests and updated documentation. Keep generated figures and metrics synchronized with code. Never alter metrics by hand to make results look better.

## Attribution and licensing

The original 2024 coursework was a group project, and this Python reconstruction is a separate AI-assisted release. Preserve `ATTRIBUTION.md` and the [limitations](docs/limitations.md). Contributors must own, or have the right to license, any new code or images. Do not include proprietary KUKA/Autodesk assets, restricted university material, or personal data without permission.

## Safety

This package is not an industrial controller or safety system. Do not contribute real-hardware interfaces without prior safety review and explicit maintainer approval.
