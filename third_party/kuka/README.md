# KUKA KR 20 R3100 description

These three files are verbatim from [kuka-ros/kuka_robot_descriptions at 5ddbc41ce8726fd680bcc19562d78bcabfbdf96d](https://github.com/kuka-ros/kuka_robot_descriptions/tree/5ddbc41ce8726fd680bcc19562d78bcabfbdf96d).

| Local file | Upstream path |
| --- | --- |
| `kr20_r3100_macro.xacro` | `kuka_iontec_support/urdf/kr20_r3100_macro.xacro` |
| `kr20_r3100_joint_limits.yaml` | `kuka_iontec_support/config/kr20_r3100_joint_limits.yaml` |
| `LICENSE` | `LICENSE` |

The description is distributed under [Apache 2.0](LICENSE). The parser reads the revolute chain, `tool0`, flange, link masses and model limits directly from these files. Mesh paths in the upstream xacro are retained as source references. This repository does not load or distribute the meshes.
