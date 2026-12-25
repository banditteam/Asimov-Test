# Flex walk

Flex uses 80 observations, a gait clock and 23 actions. This adaptation uses the reference walker configuration with Bandit motor limits and no extra firmware filtering or delay. The original 25 DoF run averaged 0.443 m/s at 0.40 commanded. It finished upright but exceeded the Menlo distance window. The original strict test remains available.

From the repository root after setup

```powershell
& $Python policies/run.py flex
```

[Model card](MODEL_CARD.md) · [Checkpoint provenance](source.json) · [Upstream](https://huggingface.co/eckartal/asimov-flex/tree/524060d58e9bdda910af13aaac34d1f5dd52c0ab)

Simulation only. Keep policies/walk and the robot descriptions available.
