# Forward jump

The controller uses 78 inputs and 23 outputs with the shared Menlo walking configuration. The 0.30 command triggers one jump. Both variants run under gravity. The 33 DoF tail holds neutral. Use jump_33 for the articulated model.

From the repository root after setup

```powershell
& $Python policies/run.py jump_25
```

[Model card](MODEL_CARD.md) · [Checkpoint provenance](source.json) · [Upstream](https://huggingface.co/dene33/asimov1-forward-jump/tree/ce4d967cacf542a5b8d636219830846a3a52ca45)

Simulation only. Keep policies/walk and the robot descriptions available.
