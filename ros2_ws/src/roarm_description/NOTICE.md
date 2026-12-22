`meshes/roarm_m3/*.stl` and the stock kinematics in `urdf/roarm_m3.urdf` come from
https://github.com/waveshareteam/roarm_ws (roarm_description, MIT licence), commit 40dbd84b (2025-07-25).

`urdf/roarm_m3_custom.urdf` and `meshes/roarm_m3_custom/*.stl` are copied from the owner's model in
~/git/roarm3.6 (urdf/model.urdf and meshes/), with mesh paths changed to package://roarm_description
and spaces in mesh file names replaced by underscores (foxglove_bridge will not serve names with spaces).

`meshes/roarm_m3_custom/Rail_Gripper_*.stl` (visual and collision) are exported from the owner's Alibre
assembly AK 450 Gripper v4 (2026-12-22), and `urdf/roarm_m3_custom.urdf.xacro` with `urdf/end_effectors/`
is the custom URDF split into the arm and its end effectors.
