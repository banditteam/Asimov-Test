# Bandit Asimov Robotics

Bandit is a community-built humanoid raccoon based on [Asimov 1](https://github.com/asimovinc/asimov-1). Walk in MuJoCo, inspect a textured URDF or edit the design in Blender.

[Website](https://getbandit.bot/) · [Bandit on X](https://x.com/Banditdotbot) · [GitHub](https://github.com/banditteam)

## Choose a model

| Model | Status | Description | Simulation |
| --- | --- | --- | --- |
| [25 DoF](bandit-description/25dof/) | Reference | [URDF](bandit-description/25dof/urdf/bandit.urdf) | [MJCF](bandit-description/25dof/xml/bandit.xml) |
| [33 DoF](bandit-description/33dof/) | Experimental | [URDF](bandit-description/33dof/urdf/bandit.urdf) | [MJCF](bandit-description/33dof/xml/bandit.xml) |

The 25 DoF reference includes a fixed striped tail for Bandit’s signature silhouette. It adds collision geometry to the waist and zero extra joints. Both models share the Bandit head, chest plate, body colors and walking checkpoint. The experimental model adds four moving tail sections. Each section can curl and sway. Eight simulated hinges let the tip follow the base with a delay. The physical actuator layout is still open.

## Quick start on Windows

Use Git LFS for the Blender files. From the repository root, run PowerShell with Python 3.12.

```powershell
git lfs pull
py -3.12 -m venv .venv
$Python = ".\.venv\Scripts\python.exe"
& $Python -m pip install -r requirements.txt
& $Python policies/walk/walk.py --mode test --tail base --vx 0.40 --duration 8
& $Python policies/walk/walk.py --tail base --vx 0.40 --duration 12
```

## Try the experimental tail

Run one command at a time. Close the viewer to return to PowerShell.

```powershell
& $Python policies/tail/sway.py
& $Python policies/tail/curl.py
& $Python policies/tail/wave.py
& $Python policies/walk/walk.py --tail hold --vx 0.40 --duration 8
& $Python policies/walk/walk.py --tail wave --vx 0.40 --duration 12
```

Space pauses or resumes. R restarts. The walking command takes effect after two seconds. The controller drives the torque sliders. Loading XML alone does not start the policy.

## Explore the project

- [Robot descriptions](bandit-description/README.md) cover meshes, textures, collision geometry and viewer setup.
- [Blender designs](model/README.md) include the appearance reference and the segmented tail preview.
- [Policies](policies/README.md) cover the [walking controller](policies/walk/README.md) and [tail motions](policies/tail/README.md).
- [Sources and licenses](THIRD_PARTY.md) track the upstream model and checkpoint.

## Scope

Simulation only. The head retains the original simplified collision geometry and inertia. The chest is cosmetic. The fixed tail has no separate mass. The experimental tail mass, inertia, damping, clearances and limits are provisional. Walking results do not establish physical balance, contact safety or hardware readiness.


## Motion library

Run from the repository root after installing the dependencies. Close each viewer before starting the next skill. Live simulations display motor commands. Reports go under `runs/`.

```powershell
$Python = ".\.venv\Scripts\python.exe"
& $Python policies/run.py --list
& $Python policies/run.py flex
& $Python policies/run.py jump_25
& $Python policies/run.py jump_33
& $Python policies/run.py wave
```

| Skill | Variant | Use |
| --- | --- | --- |
| [Flex](policies/locomotion/flex/) | 25 | Preferred for filming. Speed tracking remains experimental. |
| [Forward jump](policies/athletics/jump/) | 25 and 33 | One jump with landing and recovery |
| [Standing wave](policies/expressions/wave/) | 25 | Right arm gesture over learned balance |
| [Menlo walk](policies/walk/) | 25 and 33 | Reference gait |
| [Tail motions](policies/tail/) | 33 | Experimental hold, curl, sway and wave |

[Motion Studio registry](policies/registry.json) lists standalone launch commands. Each skill starts a fresh simulation. Transitions between skills still require validation.
