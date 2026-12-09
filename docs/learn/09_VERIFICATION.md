# Lesson 9 — Reproducibility, validation and honest limitations

**Level:** MSc robotics · **Time:** 30–50 min.

A scientifically useful GitHub repository does more than show attractive figures. It shows where the numbers came from, what was tested, and what the tests cannot establish.

## Verification layers

1. **Code tests:** transformations have the expected shapes and numerical properties; trajectories hit their knots; workspace sampling follows the specified step grid.
2. **Reproducibility:** a command regenerates charts and CSV files from the same functions, not screenshots manually edited after the fact.
3. **Source traceability:** each plot points to an original 2024 source and names modern adaptations.
4. **Model comparison:** different DH parameter variants produce different results; no unverified choice is silently called the final physical model.
5. **Physical validation:** a separate, later task requiring robot CAD frames, calibrated TCP, collisions, dynamics, sensors and experiments. **Not completed here.**

## Commands

```bash
python -m pip install -e '.[dev]'
python -m pytest -q
python -m wall_painting.research_gallery --out docs
python -m wall_painting.release --out docs
```

These two regeneration commands manage **different result sets**: the historical-source workspace/trajectory gallery and the newer 2026 raster/fault demonstration.

The new gallery writes CSV files to `docs/data/research` and eight figures to `docs/media/research`. Visualizations and numerical claims must be regenerated together.

## Verify compatibility between historical sources

The [generated report](../data/research/joint_limit_compatibility.json) compares the joint waypoint angles with the declared bounds from the workspace study. Joint 2 exceeds +60° at every waypoint. Joint 3 falls below −30° at B, O, C, and H. Reproducing a smooth trajectory through the source values and checking those values against a second source are separate tests.

The discrepancies are between two historical coursework conventions. Their cause and the mapping to calibrated KUKA joint coordinates remain unresolved. The report applies to the joint waypoint table. The Cartesian reconstruction interpolates its own XYZ targets independently.

## Interpreting a reproduced plot

For each figure, ask:

- Which parameter variant and frames generated it?
- What is the unit of every plotted axis?
- What joint limits and sampling intervals were used?
- Is it an original MATLAB chart, a source-derived Python reconstruction, or a new algorithmic extension?
- Which physical phenomena are excluded?

## Problems found in the historical material

- The [DH reconciliation](../provenance/dh_reconciliation.md) verifies that `d6 = 153 mm` matches KUKA tool0. The source does not establish what the `d6 = 453 mm` end frame represents.
- One matrix-formation file uses alternate DH twist signs.
- One workspace script places O at B's height; the Cartesian planning source places O on the ground.
- One joint-planning plot labels the first three joint variables as X/Y/Z; these are **not Cartesian coordinates**.
- To compare against the original MATLAB result, verify waypoint orientation, time samples, and the acceleration convention at shared knots.
- Inventor mass, inertia and torque graphs are historical work, but a validated dynamics migration is **not** part of this package.

## Professional reporting language

Prefer: “We reconstructed source-derived sampled kinematic workspaces using an explicitly identified DH variant.”

Avoid: “The KUKA robot's physical workspace and painting task have been fully validated.”

Prefer: “A reconstructed Cartesian trajectory is plotted with analytical velocity and acceleration.”

Avoid: “We verified real robot motion and painting force.”

## Your reproducibility challenge

Create a pull request that adds one trustworthy engineering metric, its underlying algorithm, one test for a known fixture, and a paragraph explaining the metric's limitations. A well-documented negative or incomplete result is more valuable than an unsupported success claim.

[Previous: Cartesian motion](08_CARTESIAN_TRAJECTORIES.md) · [Next: research extensions](10_FURTHER_RESEARCH.md) · [Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)
