# PlutoX upstream mesh assets

Source: https://github.com/NishanthARao/PlutoX-ROS-Joystick-Control, `meshes/` directory.
This integrated archive includes the six DAE files referenced by the models,
copied unchanged from source commit `412b3fb4ec1447f67da813360d2b125dace48c82`.
Run `bash scripts/swarm.sh check-meshes` to verify their Git blob hashes against
`MESH_SHA1_GIT.txt`. The fetch script remains available to download them again.
Only the source geometry is reused; the Gazebo motor/controller systems are
the existing demonstration dynamics from this workspace.
