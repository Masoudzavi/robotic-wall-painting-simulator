# Traceability: what came from 2024 and what was added in 2026

| Component | Evidence in original course submission | Reconstructed in this repository | Still missing |
|---|---|---|---|
| 6R DH robot | Six joint transforms in MATLAB Live Script | Source-derived standard-DH FK, Jacobian & numerical tests | KUKA calibration / known tool frame |
| IK | Single source MATLAB link-5 IK query; output not independently confirmed | Position-only optimization, 116 target position IK samples, and isolated full-pose numerical IK on a known reachable model pose | Full continuous tool-pose IK + real limits |
| Painting workflow | Slides 5–8 describe move/refill/approach/paint | Synthetic state transitions and unique waypoint ledger | Actual controller, sensors, robot safety |
| Wall geometry | Course slide example 2.8 m high × 0.8 m wide | The same example with explicitly assumed x_min = -0.4 m | Verified wall installation geometry |
| Cartesian path | Cubic trajectory and flowchart concepts | Idealized 116-point serpentine raster and cubic joint interpolation | Feasible robot motion along the wall |
| Coverage | Surface target goal, no real paint data | Idealized 2D footprint estimate | True deposition, overlaps, edges and pressure |
| Fault recovery | No implemented fault recovery in source materials | New 2026 simulated localization-fault, safe-stop and resume flow | Physical safety validation and measured timing |
| 2 N contact requirement | Design/flowchart reference | Not implemented | End-effector physics, force control and sensor |
| Inventor dynamics | Static/dynamic plots in slides | Not imported as verified figures | Inertia/unit reconciliation and independently tested dynamics |
| Proposed sensors | Float switch / laser standoff selection | Not implemented | Electronics and sensing feedback |
| Physical robot | No successful real wall painting demonstrated | Not implemented | Entire physical deployment / safety review |

## Known mismatches and engineering cautions

- The later abbreviated portfolio says 2.8 m × 7.0 m, but source deck's example is **2.8 × 0.8 m**; the current model uses the latter deliberately.
- A conceptual 5-DOF minimum is mentioned in the original slides; the chosen commercial manipulator and six-row DH table have **six revolute joints**.
- The reconstructed DH model's zero joint pose gives an end-frame coordinate below the assumed `z=0` floor in the illustrative base frame. This shows an unresolved **frame alignment problem**, not a physically located arm.
- Original MATLAB IK targeted the fifth link of a six-link tree; the Python model calculates the end of the sixth transform. Neither establishes a roller TCP.
- The payload of 9 kg was a **design requirement**, not an experimentally verified tool loading capacity.
- Dynamics properties from Inventor cannot be safely reconstructed by copying the original moment/inertia values without full unit/frame verification.
- The browser visualization, logical task simulator and generated raster figures are **modern additions**, not original 2024 implemented software.
