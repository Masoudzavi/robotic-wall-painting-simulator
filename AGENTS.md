# Instructions for coding agents (Codex)

## Goal

Goal (v1.1, Option B): an audited, corrected reconstruction of the 2024 coursework. Verify the coursework model
against the KUKA KR 20 R3100 model, publish errata, and run one feasibility check of roller orientation, joint
limits, wall/floor clearance and continuity. Larger extensions (mesh collision, dynamics, viewer) are out of scope.

## Hard rules
1. Work only on the branch named in the task. Never push to main, never merge, never force-push, never rewrite history.
2. Never invent a number. Every physical parameter (tool size, mass, base position, speeds, margins) lives in
   configs/*.yaml with a `source:` field: `urdf`, `datasheet`, `matlab:<file>`, `inventor:<file>`, `assumed`, or `unknown`.
   If a value is unknown, write null and list it under "Questions for Masoud" in your report. Do not guess.
3. Never weaken a test, loosen a threshold, add `xfail`/`skip`, or widen a tolerance to make a gate pass.
   If a gate fails, leave it failing and explain why in the report.
4. Never edit generated outputs by hand (docs/data/**, docs/media/**, metrics files). Regenerate them with the scripts.
5. Never commit original 2024 coursework files (MATLAB .mlx/.m, reports, slides, Inventor files, screenshots)
   unless the task says Masoud confirmed permission.
6. Third-party files go under third_party/ with their licence and a README noting the source URL and commit hash.
7. If a required package (pin, coal, toppra) cannot be installed, stop and report. Do not reimplement it.
8. Do not write or change text that describes Masoud's personal contribution. Leave the marked placeholders.
9. Keep the v1 code available under examples/legacy/ when replacing it; do not delete history.

## Every task ends with
- `python -m pytest -q` passing, except tests explicitly expected to fail by the task.
- Regenerated outputs committed.
- A pull request whose description contains:
  1. What changed (files, one line each)
  2. Test results (counts) and the gate checklist, each item PASS or FAIL with its measured value
  3. Assumptions made, each with its config `source`
  4. Questions for Masoud
  5. Anything you were unsure about
