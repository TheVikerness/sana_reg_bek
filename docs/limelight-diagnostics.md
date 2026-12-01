# Regional_Q camera and autonomous diagnostics

Scope: Regional_Q source, reviewed on 2026-11-30.

## Camera-only helper

`LimelightDiagnostics`, Driver Station name **Limelight diagnostics** in Tests,
currently has `@Disabled`. Enable it in source and deploy before selecting it.
It uses only the Limelight3A named `limelight`, without initializing robot
motors or servos, and stops polling on shutdown.

| Driver 1 input | Action |
| --- | --- |
| A, new press | Toggle requested polling 100 / 20 Hz |
| B, new press | Pause/resume polling |
| X, new press | Toggle periodic status HTTP requests |
| D-pad Left/Right, new press | Select pipeline 0..9 |

Pipeline changes affect the camera. Normal robot initialization requests its own
configured pipeline. The production subsystem does not explicitly set polling
frequency, so this helper's 100 Hz starting rate is not a guaranteed robot rate.

Check configuration, connection, polling state, SDK-update age, camera-timestamp
change age, observed new frames/sec, requested/returned pipeline, and raw IDs/tx.
An SDK update can repeat a frozen camera frame; a cached valid target is not
proof of a fresh connection. Observed new frames/sec is limited by the helper's
loop and polling, not a direct camera FPS measurement.

Diagnostic freshness uses the larger of SDK staleness and time since camera
frame timestamp changed, plus latency, with connection/polling and finite,
nonnegative age checks. Production hasTarget() checks only cached validity and
age below maxStalenessMs. Raw detections can therefore differ from both the
freshness indicator and the turret's filtered cluster result.

Status CPU/temperature/FPS are once-per-second snapshots. Empty/zero status
fields can follow a failed SDK request. Status HTTP is synchronous and can add
loop spikes; turn it off to compare. Do not infer a camera fault from one value.

## Robot telemetry and sensor sampling

Red/Blue inherit DebugNew telemetry every 100 ms, including pose, alliance, goal,
vision offset/tags/frame age, requested/measured TPS, voltage/minimum voltage,
transfer current, motor power, dt, and frequency. dt is seconds and frequency is
1/dt. There are no built-in per-stage timing/peak fields in BekaBaseNew.

`SensorReading` caches on demand for 100 ms, independent of loop count. Shooter
voltage, each shooter-current getter, and intake transfer current use separate
instances. Repeated getters share the cached sample until expiry. Velocity
feedback still updates each shooter periodic call.

DebugNew rumbles above 4000 mA transfer current. Intake independently cuts forward
transfer above `transferCurrentLimitMilliamps = 6500`; outtaking bypasses that
cutoff and clears its latch so a later forward request can run again. Sampling
can delay recognition until the next read after cache expiry.
Bulk caching does not make every hardware read free, and per-loop telemetry,
localization, servo writes, and background camera processing can affect timing.
Measure before attributing a slowdown to a specific subsystem.

## Autonomous path safety

`PathSafety` wraps selected FollowPathCommands in **Auto 2 Tips LL**.
In **Auto Stable 3 Tips**, all ten path helpers return PathSafety-wrapped commands
and can be used directly in the editable routine. The template still idles until
a path sequence is added.

| Dashboard setting | Default |
| --- | ---: |
| `stallTimeMs` | 1500 ms |
| `maxPathTimeMs` | 10000 ms |

Motion at least 1 in/s resets the stall timer. Below that speed for the configured
stall duration, or reaching the maximum path duration, ends the wrapped path.
Failure cleanup interrupts the underlying command, stops follower/drivetrain
output, records the path/reason, and allows the surrounding sequence to continue.
Telemetry shows **Last skipped path**.

The wrapper is applied selectively, including flower approach/move/shoot paths;
some initial and parking FollowPathCommands remain unwrapped. auto_new and
wait_shoot use plain FollowPathCommand. This is a path-skip policy, not a
guarantee of collision detection or a replanned route. Later commands still run
from the actual current pose; validate that continuation physically makes sense.

OpMode shutdown must still cancel the scheduler, stop the follower, save pose,
and turn mechanisms/camera off. For vision selection and detection-latch behavior,
see [Limelight aiming](limelight-aiming.md). No hardware diagnostic result is
claimed by this documentation.
