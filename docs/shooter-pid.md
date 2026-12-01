# Regional_Q shooter velocity control

Scope: Regional_Q source, reviewed on 2026-11-30.

The active controller for Red/Blue and RobotNew autonomous routines is
`RobotNew.ShooterNew` in `bobot/RobotNew.java`. The separate
`bobot/subsystem/Shooter.java` is a different controller; its gains are not the
active ShooterNew defaults documented below.

## Hardware and target selection

Hardware names are `shooter1`, `shooter2`, and `stopper`. Both motors run in
RUN_WITHOUT_ENCODER. ShooterNew reads **abs(shooter2.getVelocity())**, member `r`,
and sends equal power values to both motors with shooter2 configured REVERSE.
It does not independently measure/regulate shooter1 speed.

`getTarget()` returns the `setTargetTPS()` override when present, otherwise
`baseVel`. Invalid/nonpositive overrides become zero. Initialization and
`turnOff()` clear the override. Standby multiplies the target by zero.
Regular Red/Blue use the Dashboard `baseVel` in FIXED mode (default 1234 TPS).

## Dashboard defaults

| ShooterNew field | Default |
| --- | ---: |
| `baseVel` / `offsetTuner` | 1234 / 0 TPS |
| `kP` / `kI` / `kD` | 0.072 / 0 / 0.001 |
| `kS` / `kV` | 0.08 / 0.00037 |
| `integralLimit` | 1000 |
| `volComp` / `nominalVoltage` | true / 12 V |
| `predictiveCompEnabled` | true |
| `shotBoostTPS` | 120 TPS |
| `shotBoostDelay` / `shotBoostDuration` | 0 / 1 second |
| `blockedPosition` / `feedingPosition` | 0.35 / 0.5 |

## Power calculation

For an enabled shooter with valid positive target and finite feedback:

```text
r = commandedTarget + activeShotBoost
v = abs(shooter2 encoder velocity)
e = r + offsetTuner - v
I = clip(I + e*dt, -integralLimit, integralLimit)
D = -measuredAcceleration
power = clip((kP*e + kI*I + kD*D + kS + kV*r)
             * nominalVoltage / batteryVoltage, 0, 1)
```

I updates only for `0 < dt < 0.25 s`. D is zero for invalid dt or missing previous
velocity. Only target jumps over 50 TPS clear the integral; small distance-target
changes retain it. Integral is clamped, without
saturation-aware back-calculation. With voltage compensation off, its multiplier
is one. Invalid/nonpositive target, invalid feedback, invalid output, or battery
voltage at/below 1 V produces zero output.

`anticipateShot()` requests the configured boost window. Closing the stopper
clears the boost timestamp. `getActiveTargetTPS()` includes active boost but not
offsetTuner; readiness callers generally use the unboosted requested target.
Voltage and each shooter's current getter use independent 100 ms SensorReading
caches; encoder velocity is sampled every shooter periodic update.

## Feed gating and autonomous commands

TeleOp and autonomous readiness require an enabled shooter, positive commanded
and offset-adjusted targets, finite velocity, and speed error strictly below
120 TPS against commanded target plus offsetTuner. Standby blocks readiness.
`isShooterAtTarget()` uses 10 TPS; `isShooterAlmostAtTarget()` checks speed at
least target minus 300 TPS. These are distinct criteria.

`RobotCommands.shoot()` requires shooter and intake. Defaults are a 2000 ms
readiness timeout, 120 TPS tolerance, 150 ms stopper delay, zero kick time, and
2400 ms total feed duration after stopper opening. Timeout skips feeding.
A completed shot closes the stopper and resumes intake; interruption or timeout
stops intake. Speed/aim are not continuously rechecked during the timed feed.
Do not schedule a conflicting intake command in the same parallel group.

`turnOff()` zeros both motors, closes the stopper, clears the override and boost,
and resets PID. `RobotNew.turnOff()` also stops intake, drive, turret updates,
and camera polling.

## Tuning

Verify the shooter2 encoder signal and motor directions first. Establish stable
stationary FIXED-mode speed, then collect [distance measurements](shooter-distance-tuning.md).
Watch requested/measured TPS, motor power, voltage, and recovery after feeding.
Initialization clears velocity feedback to NaN, motion history, and shot boost
state, preventing readiness before the first fresh encoder sample. Enable state
belongs to each shooter instance. Moving distance targets retain integral history
unless the per-update target jump exceeds 50 TPS.
Source defaults and host tests are not a physical calibration or shooting test.
