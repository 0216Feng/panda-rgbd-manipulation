[English](loaded_transfer_watch.md) | [简体中文](loaded_transfer_watch.zh-CN.md)

# In-flight attachment watch

The opt-in `owned_loaded_transfer_watch_v1` Python diagnostic monitors the
guarded private loaded transfer. It requires a fresh, in-bounds attachment
observation before dispatch, then checks new object/hand observations while
the owned ExecuteTrajectory goal is active. The same calibrated model,
2 mm translation limit and 1 degree rotation limit are used. Scene ownership
must not change. The original post-transfer check is still required.

The `bounded_receipt_alignment_v1` admission waits asynchronously for at most
150 ms if no receipt-aligned TF pair is ready. It records each attempt and the
original refusal reason; an observed pose-limit violation fails immediately.
An accepted observation is consumed once, with freshness rechecked before
dispatch. No controller command is sent during the wait. Older captures
without this admission policy retain their original immediate-preflight scope.

The Gazebo Pose bridge is headerless. The watch pairs each receipt with hand
TF at its receipt ROS time, checks both ROS and steady freshness (150 ms),
and requires a fresh observation within each 250 ms steady-clock window.
Receipt alignment is not acquisition-time synchronization. The watch is
simulation-only; it is neither continuous collision checking nor a hardware
safety function.

An out-of-bounds sample, invalid ownership or observation gap causes a request
to cancel only the owned goal. An action acknowledgement and canceled result
are protocol evidence, not proof of physical stop. A watch failure prevents
placement and does not trigger automatic retry or model recalibration.

`--loaded-transfer-watch-policy owned_loaded_transfer_watch_v1` is supported by
the controlled Python smoke runner. Existing profiles and acceptance gates
are unchanged.
