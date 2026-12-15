[English](README.md) · [简体中文](README.zh-CN.md)

# v1.3 scene-stratified planning study

**Release withheld.** Staged planning solved all 80 inputs. Minimum sampled clearance across 48 barrier tasks was 7.175 mm. Upstream RRT* solved just 3 of those barrier tasks, leaving a shortfall of 17 against the required 20 exact pairs.

[Criteria](../v1.3.0-plan.md) · [Registration and model digests](registration.json) · [Primary table](primary.csv) · [Extension table](reserve.csv) · [Statistics and verdict](summary.json)

## Two independent blocks

Tested commit `4af1c694`. Cases 10 and 76 and their controls ran in [forward](forward.json) and [reverse](reverse.json) order first. Staged planning solved 4/4 with barrier clearances of 8.326 and 8.330 mm. Both blocks use fresh layouts and seeds. Training cases and the [prior pooled study](../v1.3-holdout/README.md) are excluded. The three methods share each problem and run once in rotating order. Trials are plan-only.

| Block | Upstream RRT* | Accelerated objective RRT* | Staged | Barrier pairs | Free pairs | Median free cost reduction |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Primary | 17/40 | 13/40 | 40/40 | 1 | 16 | 0.432% |
| Extension | 18/40 | 16/40 | 40/40 | 2 | 16 | 0.398% |
| Combined | 35/80 | 29/80 | 80/80 | 3 | 32 | 0.407% |

Staged solve rate exceeded upstream by 56.25 percentage points, with an approximate conservative paired 95% interval of 37.91 to 67.95 points. The free-space 95% reduction interval was 0.311% to 0.466%, meeting the maximum 1% regression criterion. The primary point estimates qualified for one extension due to insufficient overlap. That extension is now exhausted. A WSL session change prevented process ownership verification before the first extension dispatch. The unused registration had 0 attempts. Its digest is preserved and all fields except session identity and process visibility matched the replacement registration.

## Why the barrier evidence is insufficient

Upstream failed on transfer in all 16 baseline and all 16 mirrored barrier tasks. Wide tasks added 5 transfer failures and 8 return failures. All 45 returned approximate solutions and timed out. Staged-only successes count toward solve rate. Relative cost requires an upstream path.

| Wide barrier ID | Upstream integral | Staged integral | Reduction |
| --- | ---: | ---: | ---: |
| 32 | 10.237149 | 7.569088 | 26.06% |
| 42 | 9.224230 | 7.994501 | 13.33% |
| 62 | 9.818911 | 7.957667 | 18.96% |

Median reduction was 18.96%. Using registered seed 13013 with 10,000 paired bootstrap draws gives a nominal 95% interval of 13.33% to 26.06%. The pairs cover one family and the bounds are the observed extremes. The single primary pair yields a degenerate interval. The numerical comparison to 5% passes, but the separate count requirement fails. A population-wide claim about barriers is unsupported.

## Timing and quality

| Method | Median time to first exact solution (95% interval) | Exact / observed stages | Searches over 3 seconds | Tasks with timeouts |
| --- | ---: | ---: | ---: | ---: |
| Upstream | 127 ms (95–174) | 158/203 | 202 | 45 |
| Accelerated objective | 236 ms (156–350) | 142/193 | 192 | 50 |
| Staged | 48 ms (26–65) | 240/240 | 0 | 0 |

All methods had the same configured 3-second stage budget. Observed durations remain uncapped. RRT* events and staged solver calls have slightly different timing boundaries. First times are conditional on exact solutions, with whole tasks resampled for intervals. Measured overruns and interface timeout errors have separate counts. The accelerated objective had 51 approximate solutions, including 1 planning failure, and 2 successful barrier paths below 5 mm clearance. Staged search peaked at 2.9002 seconds and solver calls at 2.9086 seconds, both rounded up.

[Within-solve improvement](refinement.json) sums the three initial stage costs and the three refined costs before finding each solved task’s relative reduction. Across 48 barrier tasks the median reduction was 52.28%, with a conservative 95% sign interval of 46.86% to 56.84%. This secondary comparison measures refinement before trajectory post-processing. It contributes no release credit against upstream.

## Offline replay

The [primary records](primary.json) and [extension records](reserve.json) include successes, failures, approximate results, stage clocks and log digests. Both registrations and their receipts were rechecked in the original installation. Run these commands from the repository root to verify the public records and recompute the decision. The raw logs remain in the independent Linux workspace.

~~~bash
python3 -B scripts/diagnostics/archive_v13_split.py docs/releases/v1.3-split
python3 -B -m pytest -q scripts/diagnostics/test_archive_v13_split.py
~~~
