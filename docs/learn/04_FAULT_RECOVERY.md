# Lesson 4 — task states, fault injection, and exactly-once logical progress

**Goal:** explore basic software recovery invariants using a simulated painting sequence. This is **not** a physical robot safety example.

[`simulate_task`](../../src/wall_painting/task.py) emits events such as `INIT`, `MOVE_TO_PAINT`, `REFILL`, `APPROACH`, `PAINT_SAMPLE`, `SAFE_STOP`, `RECOVERY`, `RESUME`, and `COMPLETE` on a configurable *virtual clock*.

```bash
python examples/03_fault_recovery.py
```

For the example, an artificial localization fault is injected *before* waypoint 48 is committed. A set of completed waypoint IDs acts as a ledger. When the scripted recovery runs, processing resumes at the same pending waypoint instead of committing it twice.

**Invariant:** `len(completed_waypoint_ids) == len(set(completed_waypoint_ids))`.

This is analogous to idempotency in software, **not** proof of safe autonomous recovery. There are no encoder signals, real localization estimates, motors, emergency stops, paint supplies, or timestamps from hardware.

## Exercises

1. What happens when `recover=False`? Verify that the result status is `SAFE_STOP` and progress is incomplete.
2. Add a test for fault injection at waypoint zero and at the final valid waypoint.
3. Consider repeated faults or process restarts. How would a persistent commit log differ from the current in-memory set?
4. Define which physical requirements an actual safety-rated robot controller would need before restart is permitted.

See [the task test suite](../../tests/test_task.py) for reference checks. Continue to the [project exercises](EXERCISES.md).
