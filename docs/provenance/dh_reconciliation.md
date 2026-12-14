# Coursework DH and KUKA tool0 reconciliation

The reference is the [pinned KUKA KR 20 R3100 xacro](../../third_party/kuka/README.md). The verified coursework chain uses standard DH, the main twist sequence and the 153 mm final offset. Both chains use the same base axes for this comparison. The origin of the upstream fixed flange frame coincides with the tool0 origin. The frame rotations have different conventions, so the orientation comparison uses tool0.

| Axis | KUKA coordinate in terms of DH angle q | KUKA interval (degrees) | Interval in DH coordinates (degrees) |
| --- | --- | --- | --- |
| A1 | −q1 | −185 to +185 | −185 to +185 |
| A2 | −q2 | −175 to +60 | −60 to +175 |
| A3 | −q3 + 90° | −120 to +170 | −80 to +210 |
| A4 | −q4 − 180° | −350 to +350 | −530 to +170 |
| A5 | +q5 | −130 to +130 | −130 to +130 |
| A6 | −q6 | −350 to +350 | −350 to +350 |

The conversion keeps each interval unwrapped so that it retains the upstream range of travel. The pose conversion functions wrap equivalent angles and discard turn count. Use the unwrapped limits for solving and comparing motion. In the 2024 workspace inputs, A2 uses −175 to +60 and A3 uses −30 to +260 directly in the DH convention, so those plots sample a partly different joint region.

## Full-pose comparison

The test samples 200 seeded configurations from the KUKA joint limits and compares translation and the relative rotation angle. With the verified mapping and 153 mm offset, both residuals are below 10⁻⁹ in metres and radians. Replacing the offset with 453 mm gives a 0.300 m position residual at the same configurations. The other recorded twist-sign sequence does not pass.

The wrist-flip mapping A4 = −q4 and A5 = −q5 also matches position but requires a fixed 180° rotation about the tool Z axis to match orientation. The implementation uses the mapping in the table because it matches the upstream tool0 frame directly. A6 sign is determined by the orientation test. A position-only test cannot determine it.

## The final offset in the source files

The main table in `Matlab Final+.docx` uses 153 mm. The final January coursework scripts use 453 mm, and `matrix formation LR.mlx` additionally changes the twist signs. The final scripts do not name a tool or TCP. The interpretation of the extra 300 mm as a tool offset is a hypothesis awaiting owner confirmation.

Reproduce the check from the repository root with `python -m pytest -q tests/test_kuka_model.py`.
