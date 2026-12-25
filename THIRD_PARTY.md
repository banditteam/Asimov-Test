# Sources and changes

[Asimov 1](https://github.com/asimovinc/asimov-1/tree/844a6e625fb89bb0abe45617a141c32793efdbc1) at 844a6e625fb89bb0abe45617a141c32793efdbc1 supplies the 25 DoF model, base geometry, joints and dynamics. See [hardware](licenses/asimov/HARDWARE-LICENSE.txt) and [software](licenses/asimov/SOFTWARE-LICENSE.txt) license texts. The Bandit team changed visual geometry, paint, textures and asset references and added simulation torque motors and policy-specific joint settings.

[Menlo locomotion checkpoint](https://huggingface.co/Menlo/asimov1-locomotion-26-09-24) supplies the checkpoint and configuration. The [original model card](policies/walk/MODEL_CARD.md) declares BSD-3-Clause. SHA-256 of policy.onnx is 27754387464c8df363f099b8742978f40750a99d3420e80757207d7e8d099067.

Upstream notices apply to their respective materials. No blanket license for original Bandit assets is asserted here.


## Experimental variant

Bandit adds tail visuals, provisional dynamics, collision spheres, eight hinges and coordinated motion scripts. Both variants use the same upstream checkpoint.

The 25 DoF reference reuses the Bandit tail visuals and collision spheres as a fixed waist attachment.


## Additional checkpoints

- [locomotion/flex](https://huggingface.co/eckartal/asimov-flex/tree/524060d58e9bdda910af13aaac34d1f5dd52c0ab) · [Original model card](policies/locomotion/flex/MODEL_CARD.md)
- [athletics/jump](https://huggingface.co/dene33/asimov1-forward-jump/tree/ce4d967cacf542a5b8d636219830846a3a52ca45) · [Original model card](policies/athletics/jump/MODEL_CARD.md)
- [expressions/wave](https://huggingface.co/Menlo/asimov1-locomotion-26-10-17-upper-body-blind/tree/c6c85e6c9c7639c9050e94f10b6e0433383dfafa) · [Original model card](policies/expressions/wave/MODEL_CARD.md)

Bandit supplies local MuJoCo adapters and gesture logic. Check each upstream license and redistribution requirements before publishing weights.
