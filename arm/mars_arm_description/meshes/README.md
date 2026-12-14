# CAD meshes

Put one STL per link here, named exactly after the link:

    base_link.stl  link_1.stl  link_2.stl  ...  link_7.stl

Each mesh must be exported in its link's own frame: the origin at that link's joint axis,
Z along the arm in the home pose (see urdf/arm.urdf.xacro). Export in millimetres
(the URDF scales by 0.001), or change `mesh_scale` in the URDF.

Then rebuild (`colcon build --symlink-install --packages-select mars_arm_description`) and run with
`use_meshes:=true`.
