# Project provenance and attribution

## Original university work (2024)

- **Title:** Roll Painting Robot; MSc Mechatronics, Robot Mechanics, University of Rome Tor Vergata.
- **Course lecturer:** Dr Matteo Russo.
- **Date shown on the title slide:** 16 January 2024.
- **Group 9 members listed on the original presentation:** Masoud Esmaeili Zavieh Kord, Mohammad Zarvani, Mohammad Hossein Dadfar and Behnam Salehi.
- **Original activities documented in user-provided source materials:** proposed workflow and sensors, KUKA industrial arm selection, DH/kinematic analysis, workspace evaluation, Autodesk Inventor CAD and dynamics figures. The materials do not independently establish the contribution split between team members.

## Modern reconstruction (2026)

- The files under `src/wall_painting/`, `tests/`, `docs/index.html`, `examples/legacy/app.js`, and generated figures/data constitute new software/documentation built from the problem specification and the recorded DH parameters, with AI assistance.
- The v1.1 reconciliation checks the 153 mm standard-DH chain against the pinned KUKA tool0 pose. The reconstructed roller, bracket and clearance geometry use separate assumptions.
- The new state machine, browser interaction and generated visualizations are explicitly *2026 additions*; they must not be presented as original 2024 implemented features.
- The [Research Gallery source inventory](docs/original_coursework/PROVENANCE_AND_RIGHTS.md) maps the historical workspace and waypoint inputs to the new AI-assisted calculations, figures, and lessons.
- The repository omits original course slides, source documents, CAD exports, Inventor renders and meshes. The [vendored KUKA robot description](third_party/kuka/README.md) carries its upstream Apache 2.0 license and source record.

## Studied references

- KUKA ROS robot descriptions: https://github.com/kuka-ros/kuka_robot_descriptions
- Six-axis robotics simulation: https://github.com/jams286/robot_arm_6dof
- Surface-coating robotics: https://github.com/lloyd9179/Railcar-Spray-Coating-Automation
- Wall raster/coverage concepts: https://github.com/VBorjaDD/wallbot

Do not copy third-party source files, graphics, CAD or model meshes without checking and preserving their applicable license, copyright and notices.

## Rights and public-release check

The owner approved publication of the reconstruction, the stated group credits and the reuse of the coursework’s numeric inputs. On 14 December 2026, the owner separately confirmed permission to publish the [historical errata](docs/errata.md#findings-in-the-2024-coursework-code), including the findings about the 2024 MATLAB and dynamics sources. The original shared files, images and documents remain private. The MIT license covers the new reconstruction.
