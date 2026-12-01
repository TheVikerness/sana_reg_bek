# Regional_Q heading, localization, and turret calibration

Scope: Regional_Q source, reviewed on 2026-11-30.

`Drive` supplies pose and manual driving. `Turret` handles both autonomous and
TeleOp aiming. Runtime positions are inches; headings are radians from +X,
positive counterclockwise. Autonomous `PoseFactory.degrees()` inputs express
headings in degrees and convert them for runtime use.

## Drive and pose

`bobot/subsystem/Drive.java` creates the follower through `pedro/Constants.java`.
If follower creation returns null, Drive has a direct Mecanum/Pinpoint fallback.
The active Pedro localizer uses its own constants; fallback offsets are not
necessarily the active calibration.

`Drive.drive()` applies a 0.05 stick deadband, then sends
`f.manual(forward, -strafe, -turn)` to the follower. DebugNew uses manual chassis
rotation; it does not implement chassis heading hold or 90-degree chassis snaps.

`RobotNew.init(hw)` uses a saved PoseStorage pose or `(135, 9, pi/2)`.
Explicit autonomous start poses take precedence. PoseStorage keeps finite pose
copies in app-process memory, so it supports an auto-to-TeleOp transition without
persisting through an app restart or power cycle.

Driver 1 D-pad Up in DebugNew/Red/Blue resets to `(135, 9, pi/2)`, clears the
vision offset, and resumes tracking. Only use it at that physical pose. Setting
field pose does not calibrate pod spacing or verify odometry.

## Shared turret calibration

Both auto and TeleOp use `bobot/subsystem/Turret.java` and servos named `servo1`
and `servo2`.

| Dashboard field | Default |
| --- | ---: |
| `degreesPerServoUnit` (degrees per full servo position unit) | 395.102 |
| `centerPosition` | 0.5 |
| `centerAngleDegrees` | 180 |
| `minAngleDegrees` / `maxAngleDegrees` | 15 / 345 |
| `reverseServo1` / `reverseServo2` | false / false |
| `turnLeadSeconds` | 0 |
| `servoDegPerSec` | 400 |
| `atTargetDeg` | 1.5 |

The servo midpoint faces backward relative to the robot. The baseline is:

```text
predictedHeading = robotHeading + headingRate * turnLeadSeconds
baselineYaw = atan2(goalY - robotY, goalX - robotX)
              - predictedHeading - pi + aimTrim
commandedYaw = baselineYaw - radians(visionOffset)
servoPosition = centerPosition + (targetAngle - centerAngleDegrees) / degreesPerServoUnit
```

Equivalent yaw angles are selected within the reachable range; otherwise the
nearest angular limit is commanded and `isOutOfRange()` is set. Limits intersect
servo positions 0..1 with configured angle limits, plus a 0.5-degree margin.
With defaults, the allowed internal angle is 15.5..344.5 degrees.
`getKV()` evaluates `1 / degreesPerServoUnit` dynamically, so Dashboard scale changes apply.

## Field targets

`Turret.selectFieldTarget(pose)` splits X/Y at 72 inches:

| Region | Target (inches) |
| --- | --- |
| Southwest | (58, 60) |
| Southeast | (86, 60) |
| Northwest | (58, 84) |
| Northeast | (86, 84) |

DebugNew's target selector fixes the southern row and initially chooses west/east
from robot X. Red and Blue then retain that target through a configurable
hysteresis band around X=72 (default 2 inches): west switches to east above X=74,
and east switches to west below X=70. Start and pose reset clear the selection.
The autonomous selector above keeps its existing X/Y=72 split. Alliance changes
select vision tag IDs, not a different row of physical targets.

## Range calibration

**Turret range calibration** (`TurretRangeCalibration`) currently has `@Disabled`.
If deliberately enabled, Start commands both servos to 0.2; driver 1 A commands
0.8 and B returns to 0.2. Measure the turret rotation between those positions:

```text
servo position per degree = 0.6 / measuredDegrees
degreesPerServoUnit = measuredDegrees / 0.6
```

The calibration commands raw positions directly. Check physical clearance before
using it. `isAtTarget()` uses a motion estimate, not measured servo feedback.
Verify travel and signs on hardware before [vision tuning](limelight-aiming.md).
