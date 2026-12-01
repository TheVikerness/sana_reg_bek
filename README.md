# sana_reg_bek

FTC Regional Q robot project, including autonomous routines, Red/Blue TeleOps,
Pedro Pathing configuration, Limelight aiming, and shooter control.

## Getting started

Open the project in Android Studio with a compatible Gradle JDK (17 or later)
and Android SDK. Configure your SDK path locally in `local.properties`.
Team robot code lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`;
`FtcRobotController` contains the SDK controller application and samples.

From the repository root on Windows:

```powershell
.\gradlew.bat :TeamCode:assembleDebug
.\gradlew.bat :TeamCode:testDebugUnitTest
.\gradlew.bat :TeamCode:lintDebug
```

## Competition controls

Choose **Red** or **Blue** to select the corresponding AprilTag alliance.
Either driver's **Y** requests the same timed shooting sequence. Additional Y
presses during an active shot do not restart it. Driver 1 X intakes, B reverses,
and A stops intake/feeding. Driver 2 D-pad Up switches FIXED/DISTANCE shooter
targets. FIXED follows Dashboard `ShooterNew.baseVel` (default 1234 TPS).

## Guides

- [Deployment and Sloth setup](docs/sloth-setup.md)
- [TeleOp controls and state machines](docs/teleop-state-machines.md)
- [Shooter PID and readiness](docs/shooter-pid.md)
- [Shooter distance tuning](docs/shooter-distance-tuning.md)
- [Heading, localization, and turret calibration](docs/heading-controller.md)
- [Limelight aiming](docs/limelight-aiming.md)
- [Limelight and autonomous diagnostics](docs/limelight-diagnostics.md)

## Recent fixes and validation

Shooter control now preserves integral across small distance-target changes,
uses derivative on measured velocity, resets feedback at initialization, and
shares offset-aware readiness between TeleOp and autonomous. Other fixes cover
vision offset resets, 100 ms telemetry, repeated-Y handling, RGB timing, intake
jam recovery, and Dashboard settings. Turret scale is `degreesPerServoUnit`;
tag and goal selection share the 72-inch midpoint.

On December 1, 2026, all 30 host tests passed and debug APK assembly succeeded.
Lint completed with existing warnings and Kotlin metadata compatibility
diagnostics that limit its analysis. The later driver 2 Y update passed Java
compilation and the same 30 tests. No deployment or physical robot validation
was performed. Verify shooter2 encoder feedback, turret travel, feeding, and
Stop behavior on the configured robot before competition use.

Local SDK paths, generated build output, and personal IDE changes are excluded
from the published changes. The bundled FTC debug keystore is for development.
See [LICENSE](LICENSE) and upstream notices under `doc/legal/`.
