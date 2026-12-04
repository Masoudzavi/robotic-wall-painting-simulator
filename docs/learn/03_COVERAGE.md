# Lesson 3 — raster path planning and theoretical coverage

**Goal:** generate a serpentine set of Cartesian target points for an idealized roller.

The original slide example uses a wall **0.8 m wide × 2.8 m high**. For this reconstruction, we additionally assume a **0.20 m virtual roller width** (not a measured tool). That yields four alternating vertical strokes. Sampling every 0.1 m vertically yields 29 samples per stroke and therefore **116 desired Cartesian points**.

The wall is represented as a simple coordinate plane; there is no paint fluid model, contact compliance, or collision geometry.

```bash
python examples/02_wall_coverage.py
```

Read [`raster_path` and `idealized_coverage`](../../src/wall_painting/coverage.py). The area routine marks 2D grid cells covered by a rectangular sweep footprint. Under its idealized assumptions, the default path covers 100% of the grid.

**This result does not mean 100% of a real wall was painted.** Coverage will depend on alignment, the effective roller footprint, overlap, pressure, reachability, and path tracking errors.

## Exercises

1. Repeat with `stroke_width=0.1`. How many ideal strokes and samples do you get?
2. Why does the current function reject a roller width that does not divide the wall width exactly?
3. Write a new boundary policy that allows partial last stripes; document how overlap changes your coverage metric.
4. Propose a collision representation for the wall and paint container, with separate robot and roller geometry.

Continue to [Lesson 4 — fault recovery](04_FAULT_RECOVERY.md).
