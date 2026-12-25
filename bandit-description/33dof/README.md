# Bandit 33 DoF

[URDF](urdf/bandit.urdf) · [MJCF](xml/bandit.xml) · [Meshes](meshes/)

Experimental. The mount is fixed to waist_yaw_link. Four 45 g segments and four 5 g hubs add 200 g. No separate mount mass is added. Ten spheres approximate the tail. MuJoCo excludes contacts between the waist and first segment and between consecutive moving segments. Check visual seams and clearances separately. The extra actuator damping is represented in the MJCF joint damping. See [tail controls](../../policies/tail/README.md).

## Design status

The 8 DoF tail is an experimental model for expressive motion. Four sections with paired curl and sway hinges let a wave travel from the waist to the tip. The final mechanical design, actuator count and full simulation of the physical mechanism will follow in a later release. The 25 DoF model uses a fixed tail without independent motion.
