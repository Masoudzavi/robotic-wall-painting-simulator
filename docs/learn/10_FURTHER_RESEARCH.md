# Lesson 10 — Turn a course project into real research

**Level:** research-minded MSc students / robotics engineers · **Time:** independent project.

The historical Group 9 coursework is a starting point for bigger questions. The 2026 rebuild provides repeatable software examples; it does **not** close the engineering gap to a real painting cell.

## Extension A: Verify the robot geometry

Find licensed, documented robot geometry and a matching CAD/URDF joint-frame convention. Establish a base frame, joint signs, physical limits and roller tool-center-point (TCP). Compare a set of joint configurations between independent FK implementations. Do not introduce KUKA/manufacturer CAD assets until their redistribution rights are checked.

**Minimum evidence:** table of corresponding frames, difference norms under identical q, exact source and license for each mesh.

## Extension B: Full-pose painting planning

Create oriented roller poses along the wall. Solve IK while tracking joint continuity, orientation constraints, singularities and speed limits. Check joint-space interpolation **between** samples, not just at samples, and handle unreachable sections honestly.

**Minimum evidence:** Cartesian error, orientation error, joint margin, joint step and failure counts for full path, not just a successful single target.

## Extension C: Collision and tool contact

Model the wall, floor, container, links and roller. Add self/environment collision checks and a validated contact model. The original coursework mentions a desired **2 N** force; a number in a flowchart does not establish a force-controlled robot.

**Minimum evidence:** collision library, geometry sources, checked test cases and clearly separated simulated versus measured force.

## Extension D: Dynamics

Reconcile Inventor masses, centers of mass, inertias, frame orientation, gravity and external wrench conventions with the robot model. Then develop or reuse licensed inverse-dynamics algorithms with independently validated fixtures. Do **not** retrofit original torque graphs as proof without supporting units and reference data.

## Extension E: Teach others

Add a short notebook or terminal exercise, unit tests, and a three-minute video demonstrating one *verified* concept. Explain it in plain language first, then show equations, then code, then result, then limitations. Invite students to improve the examples via GitHub Issues.

**Suggested evaluation rubric:** correctness and reproducibility first; clarity and learning value second; visual appeal third.

[Previous: verification](09_VERIFICATION.md) · [Full learning route](START_HERE.md) · [Gallery](https://masoudzavi.github.io/robotic-wall-painting-simulator/research.html)
