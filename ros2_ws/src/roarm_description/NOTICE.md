`meshes/roarm_m3/*.stl` and the stock kinematics in `urdf/roarm_m3.urdf` come from
https://github.com/waveshareteam/roarm_ws (roarm_description, MIT licence), commit 40dbd84b (2025-07-25).

`urdf/roarm_m3_custom.urdf` and `meshes/roarm_m3_custom/*.stl` are copied from the owner's model in
~/git/roarm3.6 (urdf/model.urdf and meshes/), with mesh paths changed to package://roarm_description
and spaces in mesh file names replaced by underscores (foxglove_bridge will not serve names with spaces).
