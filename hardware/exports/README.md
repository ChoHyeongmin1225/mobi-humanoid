# Ready-to-use 3D files

STL and STEP files for the 27 printed parts, and the whole robot as one STL — print them or open them in
another CAD tool without running any code. Made by `python -m cad.exports` from params v0.20;
rerun it after changing parts or params.

- [`mobi_assembly.stl`](mobi_assembly.stl) — the whole robot at its zero pose (114,438 triangles, mm). GitHub shows it as
  an interactive 3D model. Printed parts come from the CAD; servos, horns and the phone are plain boxes and cylinders
  (the detailed shapes of bought parts belong to their makers).
- `stl/` — each printed part turned to its print orientation (the face that sits on the bed is down, mm).
  Settings, order and supports: [print list](../assembly/print_list.md) (in Korean).
- `step/` — each printed part as a solid at its place in the assembly (robot coordinates, mm), for editing.
- Parts starting with `l_` and `r_` are left and right mirror images — print both.

| Part | Side facing up when printing | Size on the bed, mm (x × y × z) |
| --- | --- | --- |
| `head_mount` | front (+x) | 59.0 × 59.0 × 4.0 |
| `head_rest` | front (+x) | 50.0 × 122.0 × 35.2 |
| `head_tilt_bracket` | front (+x) | 85.4 × 44.0 × 29.8 |
| `l_ankle_link` | left (+y) | 81.5 × 57.3 × 39.0 |
| `l_foot` | top (+z) | 100.0 × 60.0 × 50.5 |
| `l_forearm` | top (+z) | 44.8 × 37.5 × 100.0 |
| `l_hip_roll_link` | bottom (−z) | 91.4 × 44.8 × 60.3 |
| `l_hip_yaw_link` | left (+y) | 75.3 × 42.0 × 46.3 |
| `l_shin` | back (−x) | 102.1 × 44.8 × 50.8 |
| `l_shoulder` | left (+y) | 44.8 × 50.2 × 32.5 |
| `l_shoulder_shelf` | bottom (−z) | 52.0 × 55.1 × 7.0 |
| `l_thigh` | front (+x) | 86.0 × 46.8 × 25.0 |
| `l_upper_arm` | left (+y) | 44.0 × 95.0 × 25.0 |
| `neck_bracket` | top (+z) | 61.2 × 44.0 × 29.5 |
| `r_ankle_link` | right (−y) | 81.5 × 57.3 × 39.0 |
| `r_foot` | top (+z) | 100.0 × 60.0 × 50.5 |
| `r_forearm` | top (+z) | 44.8 × 37.5 × 100.0 |
| `r_hip_roll_link` | bottom (−z) | 91.4 × 44.8 × 60.3 |
| `r_hip_yaw_link` | right (−y) | 75.3 × 42.0 × 46.3 |
| `r_shin` | back (−x) | 102.1 × 44.8 × 50.8 |
| `r_shoulder` | right (−y) | 44.8 × 50.3 × 32.5 |
| `r_shoulder_shelf` | bottom (−z) | 52.0 × 55.1 × 7.0 |
| `r_thigh` | front (+x) | 86.0 × 46.8 × 25.0 |
| `r_upper_arm` | right (−y) | 44.0 × 95.0 × 25.0 |
| `torso_back` | top (+z) | 40.0 × 165.0 × 98.6 |
| `torso_front` | top (+z) | 38.4 × 165.0 × 98.6 |
| `torso_top` | front (+x) | 32.2 × 186.4 × 78.4 |
