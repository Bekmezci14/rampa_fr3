# Franka Research 3 + Franka Hand (URDF for Unity)

Source: official `franka_description` 2.9.0 (https://github.com/frankarobotics/franka_description,
Apache-2.0, see `franka_description/LICENSE` and `NOTICE`). Same package version that
franka_ros2 (jazzy) uses in `Ros/ros2_ws/docker`, so link and joint names match ROS
(`fr3_joint1..7`, `fr3_finger_joint1/2`, `fr3_hand_tcp`).

Generated inside the FR3 Docker image:

    xacro $(ros2 pkg prefix franka_description)/share/franka_description/robots/fr3/fr3.urdf.xacro \
        hand:=true ee_id:=franka_hand > fr3.urdf

Then the 12 `*_accelerometer_*` links and their fixed joints were removed (no geometry,
they only add empty bodies in Unity). Meshes are copied from `meshes/robots/fr3` and
`meshes/robot_ee/franka_hand_white`; `package://franka_description/...` paths resolve to
the `franka_description/` folder next to the URDF.

Model choice: Desk reports arm hardware 2.1 (`fr3v2_1` in franka_description). Its
kinematics are identical to `fr3` and joint limits differ only in rounding;
franka_fr3_moveit_config uses `fr3`, so `fr3` is used here.

Import: right-click `fr3.urdf` > "Import Robot from Selected URDF file".
Check after import: joint 6 range is 0.44..4.62 rad (25..265 deg), joint 4 is fully
negative (-3.08..-0.12 rad); confirm the ArticulationBody limits came through.
