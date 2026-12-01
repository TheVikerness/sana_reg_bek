
package org.firstinspires.ftc.teamcode.bobot.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.bobot.util.ShooterDistance;
import org.firstinspires.ftc.teamcode.bobot.util.TeleOpTargetSelector;
import org.firstinspires.ftc.teamcode.bobot.RobotNew;
import org.firstinspires.ftc.teamcode.bobot.subsystem.Turret;
import org.firstinspires.ftc.teamcode.bobot.util.AprilTagCluster;
import org.firstinspires.ftc.teamcode.bobot.teleop.BekaBaseNew;

@Disabled
@Config
@TeleOp(name = "Alimzhan debug; ")
public class DebugNew extends BekaBaseNew {

    public static double slowMultiplier = 0.6;
    public static double targetSwitchHysteresisInches = 2.0;
    public static double manualTurretDegreesPerSecond = 120;
    public static double shooterTolerance = 120;
    public static double stopperOpenDelay = 0.15;
    public static double feedKickTime = 0;
    public static double shootTime = 2.4;

    private enum Mode { IDLE, INTAKE, OUTTAKE, SHOOT }

    private final ElapsedTime feedTimer = new ElapsedTime();
    private final TeleOpTargetSelector targetSelector = new TeleOpTargetSelector();
    private Mode mode = Mode.IDLE;
    private Pose target;
    private Pose correctedTarget;
    private boolean blueAlliance;
    private boolean distanceBasedShooting;
    private boolean tracking = true;
    private boolean manualLastLoop;
    private boolean feeding;
    private boolean compensationTriggered = false;
    private double previousHeading;
    private double min_Volts = 100;
    private boolean transferOverloaded;
    private long lastRumbleNanos;
    private long lastTelemetryNanos;

    @Override
    protected void onStart() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        r.turnOn();
        r.shooter.turnOn();
        r.shooter.setStandby(false);
        r.shooter.setFeeding(false);
        blueAlliance = initialBlueAlliance();
        r.turret.setVisionCluster(blueAlliance
                ? AprilTagCluster.BLUE_ALLIANCE : AprilTagCluster.RED_ALLIANCE);
        initializeTracking();
        distanceBasedShooting = false;
        r.shooter.setTargetTPS(getShooterTargetTPS(
                r.drive.getPose().distance(selectFieldTarget(r.drive.getPose()))));
        transferOverloaded = false;
        lastRumbleNanos = 0;
        lastTelemetryNanos = 0;
        min_Volts = 100;
        setMode(Mode.IDLE);
    }

    @Override
    protected void onDriveUpdate() {
        updateDrive();
    }

    @Override
    protected void onUpdate() {
        if (second_driver.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            distanceBasedShooting = !distanceBasedShooting;
        }
        if (pressed(GamepadKeys.Button.DPAD_UP)) resetTracking();

        Pose pose = r.drive.getPose();

        Pose fieldTarget = selectFieldTarget(pose);
        if (target.x() != fieldTarget.x() || target.y() != fieldTarget.y()) {
            target = fieldTarget;
            correctedTarget = null;
            r.turret.resetVisionOffset();
        }

        r.shooter.setTargetTPS(getShooterTargetTPS(pose.distance(target)));

        double headingRate = deltaTime > 0
                ? Turret.normalizeAngle(pose.heading() - previousHeading) / deltaTime : 0;

        previousHeading = pose.heading();
        updateTurret(pose, headingRate);

        double velocity = Math.abs(r.shooter.getVel());

        updateIntake(velocity);

        boolean overloaded = r.intake.getTransferCurrentMilliamps() > 4000.0;
        long now = System.nanoTime();
        if (overloaded) {
            if (!transferOverloaded || now - lastRumbleNanos >= 100_000_000L) {
                gamepad1.rumble(1.0, 1.0, 150);
                lastRumbleNanos = now;
            }
        } else if (transferOverloaded) {
            gamepad1.stopRumble();
        }
        transferOverloaded = overloaded;
        double voltage = r.shooter.getVoltage();
        if (Double.isFinite(voltage) && voltage > 1.0) min_Volts = Math.min(min_Volts, voltage);

        if (now - lastTelemetryNanos < 100_000_000L) return;
        lastTelemetryNanos = now;

        telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
        telemetry.addData("Pose", pose);
        telemetry.addData("Vision offset (deg)", r.turret.getVisionOffsetDegrees());
        telemetry.addData("Vision tags", r.turret.seesTags());
        telemetry.addData("Turret out of range", r.turret.isOutOfRange());
        telemetry.addData("Vision frame age (ms)", r.limelight.getFrameAgeMs());
        telemetry.addData("Goal", correctedTarget != null ? correctedTarget : target);
        telemetry.addData("Shooting mode (driver 2 D-pad Up)",
                isDistanceBasedShooting() ? "DISTANCE" : "FIXED");
        telemetry.addData("Requested TPS", r.shooter.getTarget());
        telemetry.addData("Distance to goal (in)", pose.distance(target));
        telemetry.addData("Shooter TPS", "%.0f / %.0f", velocity, r.shooter.getActiveTargetTPS());
        telemetry.addData("Shooter Ready", isShooterReady(velocity, shooterTolerance));
        telemetry.addData("Voltage", voltage);
        telemetry.addData("Transfer current (mA)", r.intake.getTransferCurrentMilliamps());
        telemetry.addData("Minimum Voltage", min_Volts);
        telemetry.addData("dt", deltaTime);
        telemetry.addData("freq", deltaTime > 0 ? 1 / deltaTime : 0);
        telemetry.addData("shooter motor power", r.shooter.l.getPower());
        telemetry.update();
    }

    protected boolean initialBlueAlliance() {
        return false;
    }

    protected double getShooterTargetTPS(double distanceInches) {
        return isDistanceBasedShooting() ? ShooterDistance.targetTPS(distanceInches)
                : getFixedShooterTargetTPS();
    }

    protected boolean isDistanceBasedShooting() {
        return distanceBasedShooting;
    }

    protected double getFixedShooterTargetTPS() {
        return RobotNew.ShooterNew.baseVel;
    }

    protected Pose selectFieldTarget(Pose pose) {
        return targetSelector.select(pose, targetSwitchHysteresisInches);
    }

    private void resetTracking() {
        r.drive.resetPos();
        r.turret.resetVisionOffset();
        initializeTracking();
    }

    private void initializeTracking() {
        targetSelector.reset();
        target = selectFieldTarget(r.drive.getPose());
        correctedTarget = null;
        previousHeading = r.drive.getPose().heading();
        tracking = true;
        manualLastLoop = false;
    }

    private void updateDrive() {
        if (first_driver.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.2) {
            r.drive.drive(0, 0, 0);
            return;
        }

        double scale = first_driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.2
                ? slowMultiplier : 1.0;

        r.drive.drive(first_driver.getLeftY() * scale, first_driver.getLeftX() * scale,
                first_driver.getRightX() * scale);
    }

    private void updateTurret(Pose pose, double headingRate) {
        boolean trackingChanged = pressed(GamepadKeys.Button.DPAD_LEFT);
        if (trackingChanged) {
            tracking = !tracking;
            if (!tracking) {
                correctedTarget = null;
                r.turret.setYaw(0);
            }
        }

        boolean left = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean right = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean manual = left != right;

        if (manual || !tracking || manualLastLoop || trackingChanged) {
            r.turret.invalidateVisionSettling();
        }

        if (manual || !tracking) r.limelight.periodic();

        if (manual) {
            double step = Math.toRadians(manualTurretDegreesPerSecond * Math.min(deltaTime, 0.1));
            r.turret.addYaw(left ? step : -step);
        } else if (tracking) {
            if (manualLastLoop) lockTargetHere(pose, headingRate);
            r.turret.face(correctedTarget != null ? correctedTarget : target, pose, headingRate, target);
        }

        manualLastLoop = manual && tracking;
    }

    private void lockTargetHere(Pose pose, double headingRate) {
        double angle = pose.heading() + Math.PI + headingRate * Turret.turnLeadSeconds + r.turret.getYaw()
                + Math.toRadians(r.turret.getVisionOffsetDegrees());
        double sin = Math.sin(angle);
        double distance = Math.abs(sin) > 0.2 ? (target.y() - pose.y()) / sin : -1;

        if (distance >= 1) {
            correctedTarget = new Pose(pose.x() + distance * Math.cos(angle), target.y(), 0);
        } else {
            distance = Math.max(1, Math.hypot(target.x() - pose.x(), target.y() - pose.y()));
            correctedTarget = new Pose(pose.x() + distance * Math.cos(angle),
                    pose.y() + distance * sin, 0);
        }
    }

    private void updateIntake(double velocity) {
        if (pressed(GamepadKeys.Button.X)) setMode(Mode.INTAKE);
        if (pressed(GamepadKeys.Button.B)) setMode(Mode.OUTTAKE);
        if (pressed(GamepadKeys.Button.A)) setMode(Mode.IDLE);
        if ((pressed(GamepadKeys.Button.Y)
                || second_driver.wasJustPressed(GamepadKeys.Button.Y)) && mode != Mode.SHOOT) {
            setMode(Mode.SHOOT);
        }

        if (mode != Mode.SHOOT) return;

        if (!feeding) {
            if (!isShooterReady(velocity, shooterTolerance)) {
                return;
            }

            r.shooter.setFeeding(true);
            feedTimer.reset();
            feeding = true;
        }

        double elapsed = feedTimer.seconds();

        if (elapsed >= shootTime) {
            setMode(Mode.INTAKE);

        } else if (elapsed < stopperOpenDelay) {
            r.intake.spinOff();

        } else {
            if (!compensationTriggered) {
                r.shooter.anticipateShot();
                compensationTriggered = true;
            }

            if (elapsed < stopperOpenDelay + feedKickTime) {
                r.intake.spinShoot();
            } else {
                r.intake.spinSlowShoot();
            }
        }
    }

    private void setMode(Mode next) {
        switch (next) {
            case INTAKE: r.rgb.intake(); break;
            case SHOOT: r.rgb.shoot(); break;
            default: r.rgb.idle();
        }
        mode = next;
        feeding = false;
        compensationTriggered = false;
        r.shooter.setFeeding(false);

        switch (mode) {
            case INTAKE: r.intake.spinIn(); break;
            case OUTTAKE: r.intake.spinOut(); break;
            default: r.intake.spinOff();
        }
    }

    private boolean pressed(GamepadKeys.Button button) {
        return first_driver.wasJustPressed(button);
    }
}
