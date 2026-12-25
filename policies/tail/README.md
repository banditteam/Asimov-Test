# Experimental tail motions

Four moving sections each have a curl and sway hinge. The runner coordinates eight torque motors with delayed sinusoidal targets and bias compensation. The eight axes describe simulated articulation. Hardware motor count remains undecided.

Run from the repository root after [setup](../../README.md). The body policy maintains stance at zero commanded velocity.

```powershell
& $Python policies/tail/hold.py
& $Python policies/tail/sway.py
& $Python policies/tail/curl.py
& $Python policies/tail/wave.py
& $Python policies/tail/wave.py --mode test --duration 8
```

Hold targets neutral. Sway moves sideways. Curl bends vertically. Wave combines both. Each launcher accepts the walking runner options. Inspect tracking error, speed, requested torque and contacts. The runner uses a 3 Nm torque cap and flags unexpected contact in these free-space tests. These limits are simulation estimates.

## Design status

The 8 DoF tail is an experimental model for expressive motion. Four sections with paired curl and sway hinges let a wave travel from the waist to the tip. The final mechanical design, actuator count and full simulation of the physical mechanism will follow in a later release. The 25 DoF model uses a fixed tail without independent motion.
