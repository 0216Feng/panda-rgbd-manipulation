[English](singleton-pregrasp.md) | [简体中文](singleton-pregrasp.zh-CN.md)

# Guarded stationary pre-grasp alignment

In formal slot `obstacle.positive_y_barrier.07.python` at `b21726ec`, the Cartesian response was complete, with one arm point and zero duration. The online-outside profile did not reach the existing stationary verifier; the retimer correctly rejected the singleton. The old failed slot and aborted campaign do not change.

The candidate sends an eligible singleton to the existing stationary verifier only on the guarded online-outside route. The original owner/phase, fresh stationary nine-axis feedback, joint drift, measured FK, bounds, scene collision and world clearance checks all still apply. It issues no arm command for alignment and does not make a multi-point path optional. Replay rejects an alignment proof which overlaps a controller dispatch or omits required route evidence.

For development only, the paired declaration/execution commands for the same layout are `python3 scripts/diagnostics/run_contact_loss_witness.py --case positive-singleton` and the same command with `--execute`. If the planner returns multiple points, a normal task result does not exercise the repaired branch. This diagnostic awards no formal slot.
