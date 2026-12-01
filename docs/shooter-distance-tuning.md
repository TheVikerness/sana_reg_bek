# Regional_Q shooter distance tuning

Scope: Regional_Q source, reviewed on 2026-11-30.

`bobot/util/ShooterDistance.java` defines the distance-to-speed relationship used
by DISTANCE TeleOp mode and the autonomous routines.

## Equation and units

```text
d = planar distance from robot pose to selected goal, in inches
TPS(d) = 5.84216*d + 1049.03115 - 25
       = 5.84216*d + 1024.03115
```

Negative or nonfinite distance returns zero. The coefficients are source
constants, without a Dashboard linear/quadratic selector, calibration fallback,
or measured-range clamp. Edit ShooterDistance to persist a revised fit.
Distance excludes camera height, projectile trajectory, and unmeasured shooter
mounting offsets. Manual corrected aim points do not change the goal used for
speed calculation.

## TeleOp modes and targets

Red/Blue start in FIXED mode using Dashboard baseVel (default 1234 TPS). Driver 2 D-pad Up toggles DISTANCE once
per press. Both modes use the same ShooterNew PID, feedforward, voltage
compensation, power clamp, and temporary shot boost.

The target selector uses `(58,60)` for robot X below 72 inches, otherwise
`(86,60)`. Red/Blue select the AprilTag alliance filter at Start; driver 2 Y
requests shooting. DebugNew reports the selected goal in
telemetry and clears vision correction when that goal changes.

## Measurement OpMode

**DebugNew Shooter Distance Tuning** has `@Disabled`. If enabled deliberately,
it inherits driver behavior and uses Dashboard `DebugNewShooterTuning.tuningTPS`
(default 1234). Its `isDistanceBasedShooting()` override always returns false:
**driver 2 D-pad Up cannot enable distance mode in this tuner**.

1. Verify localization and physical distances. Driver 1 D-pad Up resets pose to
   `(135,9,pi/2)`; use it only at that actual pose.
2. Place the robot at several distances to the currently selected goal, keeping
   the same side of the X=72 target boundary during a measurement series.
3. Adjust tuningTPS until stationary shots are repeatable. X intakes, Y requests
   a timed shot, and A stops intake/feed.
4. Record distance, requested TPS, measured speed, and shot result. Account for
   the controller's temporary boost when interpreting active-target telemetry.
5. Fit the new data, update ShooterDistance, deploy, and validate DISTANCE mode
   in Red/Blue across the measured range.

## Autonomous use

| Routine | Driver Station name | Target speed |
| --- | --- | --- |
| `auto_new` | Auto 2 Tips | ShooterDistance each loop |
| `auto_new_LL` | Auto 2 Tips LL | ShooterDistance each loop |
| `wait_shoot` | wait shoot park | Positive ShooterDistance result plus 36 TPS |

These routines use `Turret.selectFieldTarget(pose)` with all four targets,
update the follower, compute distance TPS, aim, and run the Seattle Solvers
scheduler. They set an explicit target every loop; an isolated baseVel change
will not replace that override.

`wait_shoot` nudges by +0.4 rad through `nudgee(r,-0.4)`, waits 6000 ms, follows
the initial shooting path while spinning up, shoots, waits 12000 ms, follows the
parking curve, then idles. Its start is `(62.8,133.5,180°)` and initial shooting
point is `(62.8,122,180°)`.

No translational shooting-while-moving compensation is wired into these TeleOps.
Turret.turnLeadSeconds is angular heading lead and defaults to zero.
Validate stationary speed and accuracy before tuning movement behavior.
See [shooter control](shooter-pid.md) and [heading/targets](heading-controller.md).
