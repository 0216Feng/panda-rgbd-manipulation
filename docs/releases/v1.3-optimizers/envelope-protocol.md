# Response-inclusive timing confirmation

The 3 s optimizer supplement measured three late MoveIt calls despite in-budget solver returns. The 2 s search slice had no call over 3 s, including on those three tasks. Preserve both observations. Use a separate check with a 2 s planner request and 1 s of headroom inside a 3 s stage envelope. This is measured admission, with no hard real-time guarantee.

Use the previously unexecuted layout generator indices 40 through 79, five families with eight inputs each. They were outside the original 40-input study, whose extension was never dispatched. This is a standalone timing confirmation. It cannot change that decision. Do not pool either samples or measurements with previous trials.

- Run upstream RRT*, standard RRTConnect and the unchanged staged candidate once each on every input, rotating the order. Use the same internal budget for all three. Retain all results. The existing acceleration ablation and optimizer comparison remain separate.
- Apply the original dual-reference thresholds unchanged, with solve rate against upstream RRT*, path quality against stock RRTConnect, 20 barrier pairs, 5% barrier reduction, at most 1% free-space regression and 5 mm staged barrier clearance. Require the same 95% lower bounds and a solve-rate difference no worse than −5 percentage points.
- Additionally require every candidate interface call, including unsuccessful ones, to finish within 3 s. Report overruns per method. Retain late solutions for cost comparison even when the timing check fails. Each measured interval spans the MTC planning pipeline call including response adapters. The outer task audit and process launch are separate.
- Use exactly 120 attempts. A registration mismatch or abnormal worker ends dispatch. No quality-based replacement or additional sampling.
