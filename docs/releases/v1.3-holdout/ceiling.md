[English](ceiling.md) · [简体中文](ceiling.zh-CN.md)

# How much could another trajectory save?

**At most 3.86605% in the median against the 20 recorded upstream successes**, under the nominal Panda model, fixed endpoints with validation tolerances, and current scoring rule. The observed staged reduction was **−0.0081%**. The 5% criterion remains unmet. The cap is a deterministic post-study diagnostic. It sets no limit on results with new reference trajectories, other layouts or a different metric.

[Trial table](trials.csv) · [Per-case bounds](ceiling.json) · [Model audit](model-check.json) · [Study](README.md)

Upstream solved 20 of 40. Any candidate meeting the minimum of 20 matched solutions against these references must include every reference success. All 16 free-space cases have individual caps below 5%. Even arbitrarily good results for the 4 barrier cases cannot remove the limitation. The two middle caps are 3.8608% and 3.8713%. No planning run was added or replaced.

## Bound for one stage

The [trajectory scorer](../../../src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_trajectory_metrics.hpp) sums Euclidean joint length times trapezoidal density on linear segments, with maximum step 0.01 rad per joint. For bounded revolute joints the [policy](../../../src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_policy.hpp) uses the translational Jacobian at panda_link8 and effective limits l,h.

```text
P(q) = max_i |2q_i − l_i − h_i| / (h_i − l_i)
density = 1 + 0.10 / (0.05 + σ_min(J)) + P(q)
```

The Jacobian bound below gives density ≥ C + P with C = 1.298500 rounded down. P is convex and 0.648-Lipschitz in the Euclidean norm. Trapezoids overestimate its exact line integral. We need no convexity assumption on the singular-value term.

1. The [validator](../../../src/panda_manipulation_cpp/src/mtc_plan_smoke.cpp) allows 0.001 rad per joint at each goal and each stage join. Round √7 × 0.001 up to 0.003. Start uncertainty is 0.003 in the first stage and 0.006 thereafter. Subtract 0.006 or 0.009 from nominal chord length to obtain a lower bound d on actual endpoint distance D.
2. Parameterize a polyline of length L by normalized arclength t on [0,1]. Subtract the actual endpoint chord to give e(t). Both ends vanish and ∫‖e′‖² = L² − D². Integrating ‖e‖ by parts with ½ − t and applying Cauchy–Schwarz gives ∫‖e‖ ≤ √((L² − D²)/12).
3. Take C plus the average of P at 128 equally spaced subinterval midpoints of the nominal chord. Jensen gives a lower sum. Subtract 0.648 times the average endpoint uncertainty, 0.003 or 0.0045, to get F. Since 0.648/√12 < 0.188, stage cost is at least

```text
L × max(C, F − 0.188 √(L² − d²)).
```

4. Cover [d,2d] by 4,096 bins. Use the left endpoint for length and the right endpoint for the subtracted square root. Beyond 2d use 2dC. Round bounds outward in millionths, sum three stages, add one micro-unit to the published upstream cost in favor of the candidate, and round each relative upper bound up to whole parts per million. Taking the median preserves pointwise inequalities.

## Bounding the smallest singular value

Express vectors in the orientation of link 3, with origin at the shoulder. In the ideal quarter-turn geometry the first two axes are orthogonal there. Their combined squared projections onto any unit vector u are bounded by ‖p × u‖² for tip displacement p. Joint 7 is coaxial with the flange offset. For columns 3 through 6 the remaining upper matrix depends only on q₄, q₅, q₆.

```text
σ_min(J)² ≤ uᵀ M u = ‖p × u‖² + Σ_{i=3..6} (uᵀj_i)²
```

- Cover [−3.2,0.1] × [−3,3] × [−0.1,3.9] by 64³ boxes. For each choose one direction from the smallest eigenvector of the mean of its eight vertex matrices. Floating point proposes directions only. Fixed-point checks verify squared norms within 10⁻⁶ of 1 and every vertex value below 0.075. The observed maximum was 0.072893 rounded up.
- With scale 10⁸, rational Taylor sums through degree 63 and remainder ≤ 4⁶⁴/64! give sine and cosine errors below 2 × 10⁻⁸ after flooring. Each elementary rotation contributes at most 4 × 10⁻⁸ in operator norm plus 3 × 10⁻⁸ per rounded product. Three products keep axis errors below 3 × 10⁻⁷. Total offset length is below 1 m. Including translation floors gives position errors below 4 × 10⁻⁷ and cross-product errors below 2 × 10⁻⁶. The URDF roll errors below 5 × 10⁻¹² per rotation and the first-axis-pair projection excess below 5 × 10⁻¹² fit in this slack. Four column outer products, the tip term, final floors and direction normalization together use less than 0.0002. Components of the scaled matrix are below 4 times the scale and direction components below 1.01 times the scale. The intermediate products and three-term sums fit signed 64-bit integers.
- For fixed unit u, the five unsquared terms have norm bounds r = (1,0.68,0.59,0.20,0.20) from downstream link lengths. In any one coordinate, first and second derivatives are bounded by b = 0.59, 0.20, 0.20 respectively. A downstream joint moves only its remaining offsets. An upstream joint rotates the whole column. Thus each pure second derivative of the sum of squares is bounded by 2 Σ(b² + rᵢ b), below 7, 2, 2. Successive linear interpolation gives a total interior allowance Σ Kᵢ Δᵢ²/8 = 0.00550018310546875 using box widths Δ. The same direction works throughout each box.
- Consequently 0.075 + 0.0002 + 0.00550018310546875 < 0.285². This argument concerns nominal kinematics and real-valued scoring. It does not certify every floating-point operation of a compiled planner.

## Detour in case 32

Comparing staged slot 95 with upstream slot 96, final length rose from 5.132590 to 5.833090 rad, mean cost per radian fell from 1.796 to 1.713 and sampled clearance increased from 5.184 to 9.656 mm. The extra length outweighed the density improvement. Total cost rose by 8.37%.

Before post-processing the staged plugin reported 2.734924 rad on return versus a nominal chord of 1.385010 rad. That stage accounts for 98.54% of excess length over the three nominal chords. A chord can intersect an obstacle, so this locates the detour without quantifying removable length. Upstream recorded only a final aggregate length, precluding stage-by-stage attribution of the difference.

## Reproduction

The [offline check](../../../scripts/diagnostics/check_cost_ceiling.py) pins the trial table and all 40 joint layouts. The [optional audit](../../../scripts/diagnostics/verify_ceiling_model.py) matched all 120 original model manifests, seeds and effective task vectors. A [native MoveIt check](../../../scripts/diagnostics/ceiling_model/check_model.cpp) confirmed variable order, bounds, interpolation and density at 128 corners and 9,872 seeded poses. Its maximum sampled σ was 0.268667 rounded up. The grid argument supplies the global bound independently of these samples.

Run the first two commands in the current checkout. For the native check, source ROS Jazzy and the ee658cb9 installation and set STUDY to the original v13-holdout-ee658cb9 directory.

~~~bash
# Current diagnostic checkout, Python 3 + NumPy
python3 -B scripts/diagnostics/check_cost_ceiling.py
python3 -B -m pytest -q -p no:cacheprovider scripts/diagnostics/test_cost_ceiling.py

# Optional native audit, with ROS Jazzy and the ee658cb9 installation sourced.
# STUDY points to the archived v13-holdout-ee658cb9 directory.
build=$(mktemp -d)
cmake -S scripts/diagnostics/ceiling_model -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" -j2
python3 -B scripts/diagnostics/verify_ceiling_model.py "$STUDY" "$build/check_model"
~~~
