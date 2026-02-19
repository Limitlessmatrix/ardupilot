# Triple Flight-Controller Active Redundancy (2oo3 Voting) – Starter Architecture

This document outlines a practical path to run **three flight controllers (FC-A/FC-B/FC-C)**,
three GPS receivers, and a companion computer that performs **2-out-of-3 (2oo3)** voting.

## Important safety note

ArduPilot does not natively support a transparent external "master voter" that merges three
full autopilot control loops in flight. The safest practical architecture is:

1. Each FC runs independently with identical airframe/mixer/limits.
2. One FC is the active actuator owner at any instant.
3. Companion continuously compares telemetry from all 3 FCs.
4. On detected disagreement/failure, companion commands a controlled handover to a standby FC.

This avoids trying to blend conflicting actuator outputs in real time, which can destabilize a multicopter.

## Recommended physical architecture

- **Three FCs** with independent IMUs and power filtering.
- **Three GPS modules** (one per FC preferred).
- **Companion computer** with 3 serial links in + 1 serial/UDP out.
- **Actuator authority switch**:
  - Preferred: external PWM mux/safety controller selecting exactly one FC output bank.
  - Fallback: relay or CAN-based actuator gating with hard interlock.
- **Power**:
  - Isolate FC power rails where possible.
  - Common ground with careful star grounding.

## Data flow

- Companion receives MAVLink from FC-A/B/C (HEARTBEAT, ATTITUDE, GLOBAL_POSITION_INT,
  EKF_STATUS_REPORT/estimator status, GPS_RAW_INT, SYS_STATUS).
- Companion computes health scores + pairwise agreement metrics.
- If two FCs agree and one diverges for longer than a persistence window, mark outlier degraded.
- Companion keeps active FC if still one of agreeing pair; otherwise performs handover.

## Voting logic (2oo3)

For each epoch (e.g. 20–50 Hz):

1. Gather latest state from A/B/C with freshness timeout (e.g. 150 ms).
2. Compute pairwise distances:
   - attitude delta (deg)
   - position delta (m)
   - velocity delta (m/s)
   - yaw rate delta (deg/s) optional
3. Declare "agree" when all selected deltas are below thresholds.
4. If exactly one node disagrees with the other two for N consecutive epochs, isolate it.
5. If active FC is isolated, switch to one of the agreeing standby FCs.

### Suggested starting thresholds

- attitude: 8–12 deg
- horizontal position: 3–8 m
- vertical position: 2–4 m
- velocity magnitude: 2–4 m/s
- persistence: 0.5–1.5 s before failover

Tune in SITL and tether tests before free flight.

## Handover strategy

- Keep all FCs armed and tracking same mode/mission where feasible.
- Synchronize mode commands from companion to all FCs.
- Only one FC has actuator path enabled.
- On handover:
  1. freeze new high-level commands briefly (100–300 ms),
  2. switch actuator mux,
  3. re-enable command flow,
  4. announce event over GCS + onboard log.

## EKF/GPS best practices for this architecture

- Match EKF parameters across all FCs.
- Pin each FC to its own GPS and compass stack.
- Log innovation/variance and GPS accuracy continuously.
- Reject a lane if EKF unhealthy even if geometric state seems close.

## Minimal milestone plan

1. **SITL 3-node bench** with synthetic delays/dropouts.
2. **Companion voter in observe-only mode** (no switching) and compare decisions.
3. **Ground rig with live actuator mux** and forced fault injection.
4. **Tether hover tests** with scripted FC fault insertion.
5. **Progressive envelope expansion**.

## Failure modes to plan for

- Split-brain due to companion lag.
- Common-mode GPS spoofing/jamming.
- Shared power brownout across all FCs.
- Serial bus lockups.
- Mode mismatch between active and standby FCs.

Mitigate with watchdogs, bounded handover rate, and conservative flight envelope during prototype stage.
