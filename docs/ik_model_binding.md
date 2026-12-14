[English](ik_model_binding.md) | [简体中文](ik_model_binding.zh-CN.md)

# Actual IK Domains And Conservative Quality Metrics

IK consistency-vector replay now derives the seven original variable domains from the
registered source URDF: finite hard limits intersected with present safety soft limits,
in verified Panda arm order. Missing, duplicate, inverted or nonfinite definitions are
refused. The source hash and domains are part of the actual node's wrist-model descriptor.

The independent capture reader fetches the exact Git source XML bytes, verifies the model
hash and recomputes the domains. It does not accept arbitrary server-returned bounds or
use a local unregistered model. Positive consistency requires this binding; zero/legacy
queries do not require the added metadata, preserving their old behavior.

This fixes the first incomplete V3 observation: the real source/SDK joint4 upper is
`+0.0175`, while the separate conservative `PANDA_JOINT_LIMITS` quality table uses
`-0.0698`. Both values remain unchanged. Other-joint consistency entries cover the actual
unchanged SDK domains; conservative path/joint-margin quality checks remain in force.
No URDF, limit, mask, goal, budget, solver timeout or C++ query behavior changed.

The closed failed observation is retained with its original verdict. A narrow offline
vector replay is not a completed task or a new physical experiment. Fresh source-bound
software and a separately declared new observation are required before interpreting
endpoint feasibility, then complete physical validation and formal v1.1 gates remain.
