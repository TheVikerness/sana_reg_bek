package org.firstinspires.ftc.teamcode.bobot.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.bobot.RobotNew;
import org.firstinspires.ftc.teamcode.bobot.subsystem.Drive;
import org.firstinspires.ftc.teamcode.bobot.teleop.tests.DebugNew;
import org.junit.Test;

import java.lang.reflect.Field;
import java.util.Collections;
import java.util.Map;

import static org.junit.Assert.assertEquals;

public class DebugNewDriveTimingTest {
    @Test
    public void currentJoystickAppliesBeforeMechanismControlUsesFreshPose() throws Exception {
        try (Fixture fixture = new Fixture()) {
            fixture.teleop.gamepad1.left_stick_y = -1;
            fixture.teleop.observe = () -> {
                assertEquals(1, fixture.drivetrain.powers.forward(), 0);
                assertEquals(1, fixture.localizer.updates);
                assertEquals(1, fixture.drivetrain.writes);
                assertEquals(101, fixture.drive.getPose().x(), 0);
            };
            fixture.runLoop();
        }
    }

    @Test
    public void leftTriggerStopsPreviousMotionInTheCurrentLoop() throws Exception {
        try (Fixture fixture = new Fixture()) {
            fixture.drive.drive(1, 0, 0);
            fixture.teleop.gamepad1.left_stick_y = -1;
            fixture.teleop.gamepad1.left_trigger = 1;
            fixture.teleop.observe = () -> {
                assertEquals(0, fixture.drivetrain.powers.forward(), 0);
                assertEquals(0, fixture.drivetrain.powers.strafe(), 0);
                assertEquals(0, fixture.drivetrain.powers.turn(), 0);
                assertEquals(1, fixture.localizer.updates);
                assertEquals(1, fixture.drivetrain.writes);
            };
            fixture.runLoop();
        }
    }

    @Test
    public void slowDriveKeepsAxisSignsAndMultiplier() throws Exception {
        double previousMultiplier = DebugNew.slowMultiplier;
        try (Fixture fixture = new Fixture()) {
            DebugNew.slowMultiplier = 0.6;
            fixture.teleop.gamepad1.left_stick_y = -1;
            fixture.teleop.gamepad1.left_stick_x = 1;
            fixture.teleop.gamepad1.right_stick_x = -1;
            fixture.teleop.gamepad1.right_trigger = 1;
            fixture.teleop.observe = () -> {
                assertEquals(0.6, fixture.drivetrain.powers.forward(), 1e-9);
                assertEquals(-0.6, fixture.drivetrain.powers.strafe(), 1e-9);
                assertEquals(0.6, fixture.drivetrain.powers.turn(), 1e-9);
            };
            fixture.runLoop();
        } finally {
            DebugNew.slowMultiplier = previousMultiplier;
        }
    }

    private static class ObservedTeleOp extends DebugNew {
        Runnable observe;

        void attach(RobotNew robot) {
            r = robot;
            gamepad1 = new Gamepad();
            gamepad2 = new Gamepad();
            first_driver = new GamepadEx(gamepad1);
            second_driver = new GamepadEx(gamepad2);
        }

        @Override
        protected void onUpdate() {
            observe.run();
            // Stop before unrelated shooter/intake hardware is polled.
            throw new LoopObserved();
        }
    }

    private static class LoopObserved extends RuntimeException {}

    private static class Fixture implements AutoCloseable {
        final ObservedTeleOp teleop = new ObservedTeleOp();
        final TestLocalizer localizer = new TestLocalizer();
        final TestDrivetrain drivetrain = new TestDrivetrain();
        final Drive drive = new Drive();
        final RobotNew robot = RobotNew.getInstance();
        final Field robotDrive;
        final Object previousDrive;

        Fixture() throws Exception {
            Field follower = Drive.class.getDeclaredField("f");
            follower.setAccessible(true);
            follower.set(drive, new Follower(localizer, drivetrain, null));
            robotDrive = RobotNew.class.getDeclaredField("drive");
            robotDrive.setAccessible(true);
            previousDrive = robotDrive.get(robot);
            robotDrive.set(robot, drive);
            teleop.attach(robot);
        }

        void runLoop() {
            try {
                teleop.loop();
            } catch (LoopObserved expected) {
                return;
            }
            throw new AssertionError("Mechanism control was not reached");
        }

        @Override
        public void close() throws Exception {
            robotDrive.set(robot, previousDrive);
        }
    }

    private static class TestLocalizer implements Localizer {
        int updates;
        Pose pose = new Pose(100, 9, Math.PI / 2);

        @Override public void update() { pose = pose.withX(100 + ++updates); }
        @Override public Pose pose() { return pose; }
        @Override public void setPose(Pose pose) { this.pose = pose; }
        @Override public MotionState state() { return null; }
        @Override public void reset() {}
    }

    private static class TestDrivetrain implements Drivetrain {
        DrivePowers powers = DrivePowers.zero();
        int writes;

        @Override public void drive(DrivePowers powers, boolean manual) {
            this.powers = powers;
            writes++;
        }
        @Override public void stop() { stop(false); }
        @Override public void stop(boolean brake) { drive(DrivePowers.zero(), true); }
        @Override public double maxScaling(DrivePowers a, DrivePowers b) { return 1; }
        @Override public double interpolateVelocity(double a, double b, double t) { return 0; }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
    }
}
