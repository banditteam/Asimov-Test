# Robot descriptions

Open [25dof](25dof/) or [33dof](33dof/). Drop one complete variant folder into a URDF viewer and select `urdf/bandit.urdf`. Loading both variants together can cause filename conflicts. Each folder is portable with its own `meshes/` directory.

Keep OBJ, MTL and PNG files together. The head and chest share a color atlas. Both models use the same tail texture. The reference tail stays fixed to the waist. STL body colors come from the descriptions. Viewer support varies. Hands can overlap hips at zero angles. The policy starts from a different pose.

Use `xml/bandit.xml` for MuJoCo. The floating base is excluded from the advertised joint count. Each variant contains its own motor definitions. See the [runner](../policies/walk/README.md) for control.
