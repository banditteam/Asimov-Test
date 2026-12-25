# Standing right-arm wave

The 45-input Menlo policy controls 12 leg joints. Bandit generates the arm movement procedurally from the robot geometry. The runner checks standing and waving before opening a live viewer. Only the 25 DoF standing gesture has been confirmed. Walking while waving remains experimental and is not included.

From the repository root after setup

```powershell
& $Python policies/run.py wave
```

[Model card](MODEL_CARD.md) · [Checkpoint provenance](source.json) · [Upstream](https://huggingface.co/Menlo/asimov1-locomotion-26-10-17-upper-body-blind/tree/c6c85e6c9c7639c9050e94f10b6e0433383dfafa)

Simulation only. Keep policies/walk and the robot descriptions available.
