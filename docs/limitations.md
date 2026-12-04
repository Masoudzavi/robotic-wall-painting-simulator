# Limitations and scientific integrity

- **Not an OEM robot model:** the educational DH chain is not calibrated to the KUKA KR 20 R3100, and use of its name describes the historical model-selection exercise only.
- **No physical control:** there are no motors, encoder measurements, ROS 2 nodes, controller interfaces or physical robots connected.
- **No verified paint contact:** a virtual roller footprint is not deposition, paint thickness, force or uniformity.
- **No continuous robot trajectory:** the raster is specified in Cartesian wall coordinates; 116 position-only IK samples and isolated full-pose tests cannot establish that all 116 targets can be followed continuously.
- **No safety claims:** the `SAFE_STOP` state is a logical event. It does not ensure industrial safety stopping, collision clearance, actuator torque limits or any emergency-stop behavior.
- **Synthetic time:** the configured task durations are not measured controller execution, sensing or recovery time.
- **Unverified dynamics:** historical CAD mass properties and figures are not independently reproduced; no physically grounded force or torque is reported.
- **Source mismatch:** a later portfolio summary uses a different wall width (7.0 m); the current release intentionally uses the main 2024 course example (0.8 m).
- **Rights:** original group slides, inventor CAD, and manufacturer assets are not redistributed.

**Do not use this project to control physical equipment.**
