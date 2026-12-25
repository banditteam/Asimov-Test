# Bandit skills

[Walk](walk/) supplies the shared pretrained policy and runner. [Tail](tail/) provides procedural motions that run alongside the body controller.

Add new skills in separate directories. Document required model, joint ordering, input and output shape, timing, dependencies, attribution and a reproducible test. Keep reports under `runs/`. For training, see [Cyclotron](https://github.com/asimovinc/cyclotron). Modified models require matching training environments.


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
| [Flex](locomotion/flex/) | 25 | Preferred for filming. Speed tracking remains experimental. |
| [Forward jump](athletics/jump/) | 25 and 33 | One jump with landing and recovery |
| [Standing wave](expressions/wave/) | 25 | Right arm gesture over learned balance |
| [Menlo walk](walk/) | 25 and 33 | Reference gait |
| [Tail motions](tail/) | 33 | Experimental hold, curl, sway and wave |

[Motion Studio registry](registry.json) lists standalone launch commands. Each skill starts a fresh simulation. Transitions between skills still require validation.
