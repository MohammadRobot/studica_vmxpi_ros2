# Preparing a robot model for the Studica library

Start with the Two-Wheel Drive Bot (70222) after preserving the existing Stack
model. Then prepare the Mecanum Stack, X-Drive and the four Shanghai models.
The Classroom Kit needs a specific assembled robot design chosen first.
The [catalog](ROBOT_CATALOG.md) records the agreed initial product scope.

For each physical model, prepare one reviewed source folder or CAD export:

- Exact product/variant, BOM, assembly revision and photos of the assembled robot.
- CAD files and simplified visual meshes. Keep original CAD separate, record
  license/source, export meshes with known units and local origins, and avoid
  overly detailed fastener meshes.
- Actual mechanical dimensions and measured geometry, including wheel locations,
  wheel radii, wheel orientation, sensor mounts and base dimensions.
- Link/joint inventory with names, expected motion type, parent/child relation,
  origins and units. Provide measured sensor transforms in the agreed coordinate
  convention; label unknown transforms instead of guessing.
- Robot description using URDF/Xacro, with separate visual and simple collision
  geometry and documented inertial data. Use [REP-103](https://www.ros.org/reps/rep-0103.html)
  and [REP-105](https://www.ros.org/reps/rep-0105.html). Keep the model separate
  from physical qualification and controller configuration.
- Hardware/component inventory and reviewed wiring/sensor variants for later
  controller configuration. No live robot testing is needed for this preparation.

The project will integrate each reviewed description under its existing
`description/` tree and its associated profile under `bringup/config/profiles/`.
Do not duplicate assets in RoboHiTec. RViz and Gazebo should resolve the same
Studica-owned description; simulation and physical activation have distinct
validation gates. Include a short asset README listing provenance and
uncertainties. A model looking correct in RViz does not qualify hardware.

Engineering will validate Xacro expansion, unique TF ownership, mesh resolution,
joint and profile consistency, collision geometry, simulation observations and
model-specific qualification before marking a catalog entry supported.
