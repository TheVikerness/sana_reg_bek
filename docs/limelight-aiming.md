# Regional_Q Limelight aiming

Scope: Regional_Q source, reviewed on 2026-11-30.

The aiming stack is `Limelight` + `HybridAim` + the shared `Turret` controller.
Pose aiming supplies the baseline; AprilTag horizontal error accumulates a yaw
correction. Camera hardware is optional and named `limelight` (Limelight3A).

## Pipeline and frame handling

`Limelight.init()` requests `pipeline = 1` and starts polling if the device
exists. Changing the static pipeline field later does not switch the running
camera; the production subsystem applies it at initialization. There is no
global enabled Dashboard toggle. start()/stop() control polling directly.

`getFrameAgeMs()` is SDK staleness plus capture and targeting latency.
`hasTarget()` checks a valid cached result and age below `maxStalenessMs = 200`.
It does not independently require a matching returned pipeline index or a
nonnegative age. The diagnostic helper reports more information than this
production acceptance check.

New results are identified by Control Hub timestamp. `getHiveTx()` averages raw
horizontal tx from matching IDs. There is no per-tag position/depth correction
or camera-extrinsics transform. Regional_Q's subsystem does not define physical
camera mounting-offset fields.

## Tag clusters and alliance selection

| AprilTagCluster | IDs |
| --- | --- |
| RED | 30–33 |
| RED_AUDIENCE | 34–37 |
| BLUE_AUDIENCE | 38–41 |
| BLUE | 42–45 |
| RED_ALLIANCE | 30–37 |
| BLUE_ALLIANCE | 38–45 |

Red/Blue apply their alliance cluster at Start and keep it for the selected
OpMode. Driver 2 Y requests shooting, just like driver 1 Y. `setVisionCluster()`
clears learned offset and tag visibility state when selecting the initial cluster.
Alliance selects accepted IDs, not the physical goal row.

With no explicit cluster override, `AprilTagCluster.forTarget(x,y)` uses a 72
inch split: low-X/low-Y selects RED_AUDIENCE, low-X/high-Y RED,
high-X/low-Y BLUE_AUDIENCE, high-X/high-Y BLUE. This mapping shares the midpoint
used for Turret's X/Y=72 physical target selection.

## Hybrid correction

`Turret.face()` refreshes Limelight results, starting polling if needed. It
computes the backward-midpoint pose baseline, adjusts tx for intentional aim
bias, and calls HybridAim. The learned correction is subtracted from baseline
yaw. On a new frame, HybridAim accumulates `txGain * adjustedTx` when outside
the deadband and the estimated settled interval exceeds frame age. It limits
the offset to ±maxOffsetDeg.

| Setting | Default |
| --- | ---: |
| `HybridAim.txGain` | 0.1 |
| `HybridAim.deadbandDeg` | 0.75 |
| `HybridAim.maxOffsetDeg` | 25 |
| `Turret.servoDegPerSec` | 400 |
| `Turret.atTargetDeg` | 1.5 |
| `Turret.turnLeadSeconds` | 0 |

HybridAim, Turret, and Limelight are `@Config` classes. HybridAim gain, deadband,
and offset limit can be tuned through Dashboard.

Missing tags hold learned offset. Manual setYaw/addYaw and turret off do not
reset it. `resetVisionOffset()`, changing cluster, and initialization reset it.
TeleOp invalidates the settling interval while manual bumpers are held or
tracking is off, and again on manual release or a tracking toggle. This preserves
the learned offset while rejecting images captured before the new aiming command.
Learning resumes once a new frame was captured after that transition and the
turret's existing motion estimate is settled.
`seesTags()` checks freshness and the current alliance cluster when configured;
it is not an independent live connection check. Camera polling continues during
manual turret control and with tracking off. Turret settling is modeled, without measured feedback.

## Tuning and observation

First verify turret center, scale, travel, and correction direction on the robot.
Use [range calibration](heading-controller.md) for scale measurements and
[Limelight diagnostics](limelight-diagnostics.md) for camera-only checks.
There is no dedicated LimelightAimTuner in Regional_Q.

During normal Red/Blue operation, observe Vision offset, Vision tags, frame age,
and out-of-range telemetry. Confirm the selected alliance, stationary pose aim,
and visible tags before changing gain or settling estimates. Persist final source
settings and validate on hardware; this guide does not establish physical signs.

## AprilTag detection condition

Limelight latches `hasDetectedAprilTag()` when a new valid, sufficiently fresh
result contains any fiducial. It is not filtered to the aiming cluster.
`resetAprilTagDetection()` clears the latch. stop() clears cached frame data but
does not itself clear the latch; init() does.

`auto_new_LL` resets the latch during its approach and evaluates it once at the
ConditionalCommand branch. True selects `hiveNotTipped()`, false selects
`hiveTipped()`. It represents a detection since reset, not necessarily a tag
visible at branch time, a height measurement, or confirmed hive orientation.
