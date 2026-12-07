# Robotics vocabulary — quick reference

| Term | Plain-language explanation |
|---|---|
| DOF | Independent joint variable a robot can control. |
| DH parameters | A compact way to describe a chain of joint coordinate frames. |
| FK | Given joint angles, calculate where the modeled end frame is. |
| IK | Given a desired end pose or position, search for joint angles. |
| TCP | The reference point and orientation attached to a tool, such as a painting roller. |
| Workspace | End-frame points sampled or reachable under explicitly stated assumptions. |
| Joint limits | Allowed ranges for joint angles; source-derived limits are not automatically manufacturer limits. |
| Joint space | A representation by joint angles rather than XYZ coordinates. |
| Cartesian space | A representation by positions/orientations in a spatial coordinate frame. |
| Waypoint | Named position or joint configuration along a proposed route. |
| Spline | Polynomial path interpolation between selected points. |
| Acceleration jump | A discontinuity in a derivative; relevant for hardware smoothness and vibration. |
| Jacobian | Local relationship between joint rates and end-frame velocity. |
| Kinematic singularity | A configuration where some directions of Cartesian motion become difficult or impossible locally. |
| Inverse dynamics | Required joint torques/forces for a specified motion, under a physical model. |
| Collision checking | Testing whether modeled bodies overlap or violate clearance constraints. |
| Numerical validation | Testing equations and code against known mathematical reference cases. |
| Physical validation | Testing against real hardware and measured behavior. **Not included here.** |

Return to [Start here](START_HERE.md).
