# Walking in MuJoCo

[Original Menlo model card](MODEL_CARD.md) · [Environment](env.yaml) · [Agent](agent.yaml)

The same 78-input, 23-output ONNX policy runs at 50 Hz on both variants. Physics runs at 200 Hz. The neck uses separate PD control. The experimental tail has a separate controller. The runner reads joint order and gains from the checkpoint and configuration. Tests omit injected delay and sensor noise.

From the repository root after [setup](../../README.md), use one of these commands.

```powershell
& $Python policies/walk/walk.py --mode test --tail base --vx 0.40 --duration 8
& $Python policies/walk/walk.py --mode test --tail hold --vx 0.40 --duration 8
& $Python policies/walk/walk.py --mode test --tail wave --vx 0.40 --duration 8
& $Python policies/walk/walk.py --mode check --duration 8
& $Python policies/walk/walk.py --mode film --tail wave --vx 0.40 --duration 12
```

Base selects 25 DoF. Hold, sway, curl and wave select 33 DoF. Live is the default. Test runs headlessly. Check benchmarks rendering. Film saves 1080p video at 50 fps. Each run creates a folder under `runs/` in the current directory.

For the 8 s walk at 0.40 m/s, the test checks both single-support phases and 2.15–2.65 m of forward travel after the initial 2 s. Compare tilt, travel, torque clipping and tail contacts in the reports. This is a short smoke test.

Base keeps the striped tail rigidly attached to the waist. Hold actively stabilizes the eight experimental tail hinges.
