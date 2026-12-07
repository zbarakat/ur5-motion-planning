# UR5 Robotic Manipulation & Motion Planning

MATLAB-based Cartesian trajectory planning and workspace-feasibility analysis for a six-degree-of-freedom Universal Robots UR5 manipulator. The robot traces user-defined circular paths on a sphere while maintaining its tool axis normal to the surface.

**Status:** Coursework Parts 1 and 2 implemented (October–December 2026). Dynamic moving-target tracking and feedback-control extensions are planned, not implemented.

![UR5 tracing a near-great circle on a sphere](assets/ur5-preview.jpg)

## Technical overview

| Component | Approach |
| --- | --- |
| Robot model | Original UR5, standard Denavit–Hartenberg convention, 6 revolute joints |
| Cartesian planning | Sphere–plane intersection; latitude, longitude, and radius parameterization |
| Tool orientation | Inward surface normal, path tangent, and orthogonal cross product |
| Inverse kinematics | Sequential constrained numerical IK (`ikcon`) and eight analytical IK branches |
| Feasibility | Reachability, joint limits, wrist/elbow singularity margins, sphere and table clearance, joint-speed limits |
| Verification | Forward-kinematics pose errors; sampled joint trajectories; interpolated animation |
| Interface | MATLAB GUI with input checks, presets, draw lock, and workspace maps |

## Part 1 — Cartesian trajectory generation

The original trajectory uses a sphere of radius 120 mm, centered at `[0.45, -0.05, 0.25]` m in the base frame. A tilted cutting plane at a 40 mm offset intersects the sphere, producing a circle of radius 113.14 mm. Each desired pose combines the circular position with an inward-facing tool orientation. The script solves 181 sampled poses and interpolates 900 animation frames.

| Reported Part 1 simulation metric | Value |
| --- | ---: |
| Maximum interpolated FK position error | 0.3732 mm |
| Maximum interpolated FK orientation error | 0.0702° |
| Estimated peak interpolated joint speed | 77.12°/s |
| Configured joint-speed limit | 180°/s |
| Animation duration | 60 s |

[Watch Part 1 demonstration (MP4)](demos/part1-tilted-circle.mp4)

## Part 2 — Interactive planning and feasibility

The GUI generalizes the same trajectory to arbitrary spherical latitude, longitude, and circle radius. It checks eight shoulder/wrist/elbow IK branches and accepts a candidate when a single branch passes the seven sampled feasibility criteria. After acceptance, numerical IK and FK verification precede animation.

![MATLAB trajectory planner GUI](assets/gui.png)

### Feasibility constraints

1. IK solution exists for every sampled pose on a candidate branch.
2. All configured joint angles lie within ±360°.
3. Wrist singularity margin is at least 3° from multiples of π.
4. Elbow singularity margin is at least 5° from multiples of π.
5. Modeled arm centerline clearance from the sphere is at least 20 mm (excluding the tool segment).
6. Modeled elbow and wrist points remain at or above the table.
7. Sampled peak joint speed does not exceed 180°/s over the specified 60-second traversal.

The Part 2 report describes a sweep of 10,656 candidate circles at multiple radii. The included GUI computes a separate, coarser interactive map (37 poses per circle; 10° latitude/longitude increments). The higher-resolution sweep script/data are not included in this archive and remain to be reproduced.

![Reported workspace feasibility maps for four circle radii](assets/feasibility-map.png)

### Demonstrations

| Case | Latitude | Longitude | Circle radius | Reported result | Video |
| --- | ---: | ---: | ---: | --- | --- |
| Small cap | 70° | 90° | 30 mm | Accepted | [MP4](demos/part2-small-circle.mp4) |
| Near-great circle | 50° | −120° | 119 mm | Accepted | [MP4](demos/part2-near-great-circle.mp4) |
| Far side | 0° | −10° | 50 mm | Rejected: table clearance | Run preset Case 6 in GUI |

## Getting started

**Requirements:** MATLAB (R2019b or newer recommended), Optimization Toolbox, and [Peter Corke's Robotics Toolbox for MATLAB](https://github.com/petercorke/robotics-toolbox-matlab) with its required dependencies configured on the MATLAB path. A graphical MATLAB session is needed for the GUI and video export.

From the repository root in MATLAB, run either:

```matlab
cd part1
UR5_Sphere_Main
```

or, starting again at the repository root:

```matlab
cd part2
UR5_Sphere_GUI
```

For Part 2, select a preset or enter custom values, press **Check circle**, then press **Draw circle** if the candidate passes. Enable the save checkbox to export video and numerical data. Generated outputs are written to `UR5_Export/` beside each script. The included Part 2 source was renamed from `CourseProjectPart2.m` to match its primary MATLAB function; the numerical code has not been modified for this archive.

## Repository layout

```text
part1/   Fixed spherical trajectory and numerical IK verification
part2/   Interactive trajectory planner, analytical IK and feasibility checks
demos/   Three recorded MP4 demonstrations
assets/  GUI, feasibility map and preview images
docs/    Archived course reports (Part 1 draft; Part 2 PDF and editable DOCX)
```

## Limitations and next steps

This is a kinematic simulation, not a physical UR5 controller or certified collision-free planner. Clearance uses line segments and discrete samples rather than full link meshes or continuous collision detection. The Part 2 final numerical verification does not re-enforce both singularity margins, and all constraints have not been independently rechecked at every interpolated frame. No separate physical tool-tip offset, actuator dynamics, or sensor feedback is modeled. The reported pose errors are simulation metrics, not hardware accuracy measurements. A clean MATLAB end-to-end rerun and reproduction of the full reported workspace sweep remain verification tasks.

Planned follow-on work: manipulator dynamics, closed-loop Simulink tracking, relative pose estimation for a moving/rotating target, disturbance rejection, Monte Carlo robustness analysis, and optional ROS 2 integration. These are future extensions, not completed features.

## Attribution

Collaborative UCF EEL 4660 coursework (Fall 2026). The Part 2 contribution table attributes GUI and implementability checking to Zein Barakat, IK/animation and demonstration videos to Yaseen El-Agroudy, and report/comments to Robert Hempel. The archived Part 1 draft has unfilled contribution fields. The project uses Peter Corke's Robotics Toolbox as an external dependency; it is not redistributed here.

References:
- [Universal Robots UR5 technical specifications](https://www.universal-robots.com/media/50573/ur5_bz.pdf)
- [Peter Corke, Robotics Toolbox for MATLAB](https://github.com/petercorke/robotics-toolbox-matlab)
- Spong, Hutchinson and Vidyasagar, *Robot Modeling and Control*.

**Sharing:** Keep this coursework archive private unless the instructor and collaborators authorize public distribution. No third-party course solutions or textbooks are bundled, and no open-source license is asserted for the group work.
