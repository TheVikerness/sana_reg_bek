# Regional_Q TeleOp controls and states

Scope: Regional_Q source, reviewed on 2026-11-30.

`DebugNew` implements the shared driver behavior on `BekaBaseNew` and `RobotNew`.
Choose **Red** or **Blue** in the Competition group for automatic initial
AprilTag alliance selection.

## OpModes

| Class | Driver Station name | Status |
| --- | --- | --- |
| `Red` | Red | Enabled; starts with RED_ALLIANCE |
| `Blue` | Blue | Enabled; starts with BLUE_ALLIANCE |
| `DebugNew` | Alimzhan debug | Disabled base implementation |
| `redTeleop` / `blueTeleop` | Red TeleOp / Blue TeleOp | Disabled legacy variants |
| `DebugNewShooterTuning` | DebugNew Shooter Distance Tuning | Disabled; always uses fixed tuning TPS |

Red and Blue override `initialBlueAlliance()`. The selection is applied at Start,
so it is not overwritten by base initialization. Alliance stays fixed for the
selected OpMode. Red covers tags 30–37; Blue covers 38–45.

## Controls inherited by Red and Blue

| Driver | Input | Action |
| --- | --- | --- |
| 1 | Left stick / right X | Translation / rotation |
| 1 | Hold RT above 0.2 | Slow drive, default multiplier 0.6 |
| 1 | Hold LT above 0.2 | Stop drive output while held |
| 1 | X, new press | INTAKE |
| 1 | B, new press | OUTTAKE |
| 1 | A, new press | IDLE: stop intake/feed and close stopper |
| 1 or 2 | Y, new press | Request SHOOT |
| 1 | D-pad Down, new press | Toggle flower |
| 1 | D-pad Left, new press | Toggle tracking; off commands zero turret yaw |
| 1 | D-pad Up, new press | Reset pose to `(135,9,pi/2)`, clear vision offset, resume tracking |
| 1 or 2 | LB / RB | Manual turret rotation; opposing inputs cancel |
| 2 | D-pad Up, new press | Toggle FIXED / DISTANCE shooting |

A stops mechanism feeding, while flywheels and manual driving remain active.
Modes persist after button release. Simultaneous new mechanism presses are
processed X, B, A, then Y, giving Y the last selection.

## Tracking

Tracking starts enabled. The initial goal is selected from `(58,60)` or `(86,60)`
using robot X relative to 72 inches. Subsequent selection uses
`DebugNew.targetSwitchHysteresisInches` (default 2 inches): the west goal stays
selected until X exceeds 74, and the east goal stays selected until X drops below
70. This prevents position noise around the midpoint from repeatedly clearing
aim corrections. Start and pose reset choose the initial goal again. A zero,
negative, or nonfinite width restores the original X=72 split.
Goal coordinates appear in telemetry; there are no `targetX/targetY` Dashboard settings.
Red and Blue use the same goal selector while filtering different tag groups.

Bumpers rotate at 120 degrees/second with each step limited to 0.1 seconds of
movement. On release while tracking, `lockTargetHere()` builds a corrected aim
point from the turret direction, including the backward-facing midpoint,
heading lead, and learned vision offset. Shooter distance still uses the
original selected goal. Switching field target clears that corrected
point. Switching field target also resets the learned vision offset.
Manual yaw does not itself reset the learned vision offset.

## Shooting sequence

Start enables flywheels and tracking. Regular Red/Blue start in FIXED mode at
Dashboard `ShooterNew.baseVel` (default 1234 TPS). DISTANCE uses [ShooterDistance](shooter-distance-tuning.md).

SHOOT waits for a positive requested target and absolute speed error less than
120 TPS against the offset-adjusted target. There is no TeleOp readiness timeout.
Additional Y presses during SHOOT do not restart the sequence.
On readiness it opens the stopper,
starts a timer, waits 0.15 seconds, calls `anticipateShot()` once, then runs the
slow shooting preset. `feedKickTime = 0` skips the optional full-power kick.
At 2.4 seconds from stopper opening it returns to INTAKE.

Readiness is checked before feeding begins. The timed sequence does not
continuously gate on speed, aiming, or turret settling.

## Loop and cleanup

BekaBaseNew clears manual bulk caches, reads buttons, queues the current driving
input, updates drive once, runs the remaining controls, then updates intake,
shooter, turret, and RGB. Joystick changes and the held left-trigger stop reach
the follower in that same loop; aiming uses the newly updated pose.
Limelight results are
refreshed inside `Turret.face()` during tracking, and by DebugNew when tracking
is off or manual bumpers are held. DebugNew publishes telemetry every 100 ms;
sensor reads still use their 100 ms caches. Standby is cleared at Start, rather
than every loop, so subclasses can use it.

Stop refreshes/saves pose, turns mechanisms off, stops camera polling and drive,
closes the flower, stops rumble, and restores prior bulk-cache modes.
See [coordinates](heading-controller.md), [shooter control](shooter-pid.md), and
[diagnostics](limelight-diagnostics.md).
