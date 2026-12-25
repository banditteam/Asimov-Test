# Bandit 25 DoF

[URDF](urdf/bandit.urdf) · [MJCF](xml/bandit.xml) · [Meshes](meshes/)

Use this model for the baseline walk and for skills that expect 25 joints. The extra stock head mesh supports retained native geometry.

## Fixed tail

Five textured sections are attached directly to waist_yaw_link at their neutral pose. Ten spheres form one compound collision shape. The model keeps 26 links, 25 joints and the original waist inertia. No separate tail mass is modeled. External contacts can affect balance. Use --tail base.
