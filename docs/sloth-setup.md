# Regional_Q build and Sloth deployment

Scope: Regional_Q source, reviewed on 2026-11-30.

Run commands from the Regional_Q project root. Use its Gradle wrapper with a
compatible Android SDK and Gradle JDK. Keep local SDK paths in untracked
local.properties.

## Declared dependencies

| Library | Version |
| --- | --- |
| FTC SDK | 12.0.0 |
| Pedro core / revhub | 3.0.1 |
| Pedro tuning | 1.0.1 |
| SolversLib core / Pedro adapter | 0.3.6 |
| Sloth runtime / Load plugin | 0.3.2 |
| Slothboard Dashboard | 0.3.2+0.6.0 |
| CachingHardware | 1.0.0 |
| NextFTC control | 1.0.0 |
| JUnit for host tests | 4.13.2 |

Versions are declared in TeamCode/build.gradle and build.dependencies.gradle.
Autonomous routines use the Seattle Solvers/SolversLib command scheduler.

## Build and checks

```sh
rtk proxy ./gradlew :TeamCode:assembleDebug
rtk proxy ./gradlew :TeamCode:testDebugUnitTest
rtk proxy ./gradlew :TeamCode:lintDebug
```

Host tests belong under TeamCode/src/test/java. Robot-side diagnostic OpModes
are separate. Build success does not establish passing tests, valid physical
calibration, or a successful robot deployment.

## Full install

Sync Gradle in Android Studio and connect the intended robot controller through
USB or ADB, then run:

```sh
rtk proxy ./gradlew :TeamCode:installDebug
```

Use a full install after changing dependencies, Gradle configuration, classes
outside the hot-reloaded package, or @Pinned annotations. A hot reload cannot
install a new dependency.

## Hot reload

For supported Java changes under org.firstinspires.ftc.teamcode:

```sh
rtk proxy ./gradlew :TeamCode:deploySloth
```

Updates apply after the active OpMode ends. Add an Android Studio Gradle run
configuration for :TeamCode:deploySloth. For normal Android installation, use
:TeamCode:removeSlothRemote as the first Before launch Gradle task. Load also
wires remote removal into installDebug/installRelease.

Dashboard edits are runtime values. Save final tuning into Regional_Q source
and deploy for persistence. HybridAim is a @Config class; ShooterDistance
coefficients remain source settings.

## OpMode selection and validation

Enabled competition TeleOps are **Red** and **Blue**, both extending DebugNew.
Enabled autonomous routines are **Auto 2 Tips**, **Auto 2 Tips LL**, and
**wait shoot park**. DebugNew, shooter distance tuning, turret range calibration,
and Limelight diagnostics have @Disabled in the reviewed source.

After deploying relevant code, verify initial pose, turret travel and backward
midpoint convention, shooter2 encoder feedback, camera pipeline/alliance filter,
feeding, and Stop cleanup on the robot. No installation or hardware check was
performed for this documentation update.

Guides: [coordinates](heading-controller.md), [TeleOp](teleop-state-machines.md),
[shooter PID](shooter-pid.md), [distance tuning](shooter-distance-tuning.md),
[vision aiming](limelight-aiming.md), [diagnostics/path safety](limelight-diagnostics.md).
