package org.firstinspires.ftc.teamcode.bobot.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.bobot.RobotNew;
import org.firstinspires.ftc.teamcode.bobot.subsystem.Limelight;
import org.firstinspires.ftc.teamcode.bobot.subsystem.Turret;
import org.firstinspires.ftc.teamcode.bobot.teleop.tests.DebugNew;
import org.firstinspires.ftc.teamcode.bobot.util.AprilTagCluster;
import org.firstinspires.ftc.teamcode.bobot.util.HybridAim;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class DebugNewVisionSettlingTest {
    @Test
    public void heldManualControlInvalidatesSettlingWithoutClearingLearnedOffset() throws Exception {
        try (Fixture fixture = new Fixture()) {
            fixture.teleop.gamepad1.left_bumper = true;
            fixture.update();
            assertEquals(5, fixture.turret.getVisionOffsetDegrees(), 1e-9);

            // Simulate a long gap after the first manual loop. The next held loop
            // must invalidate that old settled interval again.
            fixture.backdateSettling();
            fixture.update();
            fixture.assertPreMotionFrameRejected();
        }
    }

    @Test
    public void releaseRejectsFrameCapturedAfterLastManualLoopThenAcceptsFreshFrame() throws Exception {
        try (Fixture fixture = new Fixture()) {
            fixture.teleop.gamepad1.left_bumper = true;
            fixture.update();
            fixture.settleAtCommandedYaw();

            // The final manual loop was one second ago. A 500-ms-old frame is
            // newer than that loop but still predates the current release command.
            fixture.backdateSettling();
            fixture.teleop.gamepad1.left_bumper = false;
            fixture.update();
            assertEquals(5, fixture.turret.getVisionOffsetDegrees(), 1e-9);

            fixture.settleAtCommandedYaw();
            fixture.backdateSettling();
            fixture.camera.frameAgeMs = 100;
            fixture.update();
            assertTrue("A later settled frame must still refine the learned offset",
                    fixture.turret.getVisionOffsetDegrees() > 5);
        }
    }

    @Test
    public void trackingOffKeepsInvalidatingSettlingWithoutClearingLearnedOffset() throws Exception {
        try (Fixture fixture = new Fixture()) {
            fixture.teleop.gamepad1.dpad_left = true;
            fixture.update();
            assertEquals(5, fixture.turret.getVisionOffsetDegrees(), 1e-9);

            fixture.teleop.gamepad1.dpad_left = false;
            fixture.backdateSettling();
            fixture.update();
            fixture.assertPreMotionFrameRejected();
        }
    }

    @Test
    public void reEnablingTrackingRejectsFramesFromBeforeTheNewTrackingCommand() throws Exception {
        try (Fixture fixture = new Fixture()) {
            fixture.teleop.gamepad1.dpad_left = true;
            fixture.update();
            fixture.teleop.gamepad1.dpad_left = false;
            fixture.update();

            fixture.backdateSettling();
            fixture.settleAtNominalGoal();
            fixture.teleop.gamepad1.dpad_left = true;
            fixture.update();
            assertEquals(5, fixture.turret.getVisionOffsetDegrees(), 1e-9);
        }
    }

    private static class TestTeleOp extends DebugNew {
        void attach(RobotNew robot) {
            r = robot;
            gamepad1 = new Gamepad();
            gamepad2 = new Gamepad();
            first_driver = new GamepadEx(gamepad1);
            second_driver = new GamepadEx(gamepad2);
            deltaTime = 0.01;
        }

        void sampleButtons() {
            first_driver.readButtons();
            second_driver.readButtons();
        }
    }

    private static class Fixture implements AutoCloseable {
        final RobotNew robot = RobotNew.getInstance();
        final TestTeleOp teleop = new TestTeleOp();
        final Turret turret = new Turret();
        final Camera camera = new Camera();
        final Pose pose = new Pose(86, 100, Math.PI / 2);
        final Pose goal = new Pose(86, 60, 0);
        final Field robotTurret = field(RobotNew.class, "turret");
        final Field robotCamera = field(RobotNew.class, "limelight");
        final Object previousTurret = robotTurret.get(robot);
        final Object previousCamera = robotCamera.get(robot);
        final Method updateTurret = DebugNew.class.getDeclaredMethod("updateTurret", Pose.class, double.class);
        final HybridAim aim = (HybridAim) field(Turret.class, "visionAim").get(turret);
        final double previousGain = HybridAim.txGain;
        final double previousDeadband = HybridAim.deadbandDeg;
        final double previousLimit = HybridAim.maxOffsetDeg;
        final double previousLead = Turret.turnLeadSeconds;
        final double previousTolerance = Turret.atTargetDeg;
        final double previousManualSpeed = DebugNew.manualTurretDegreesPerSecond;

        Fixture() throws Exception {
            HybridAim.txGain = 0.1;
            HybridAim.deadbandDeg = 0.75;
            HybridAim.maxOffsetDeg = 25;
            Turret.turnLeadSeconds = 0;
            Turret.atTargetDeg = 1.5;
            DebugNew.manualTurretDegreesPerSecond = 120;
            robotTurret.set(robot, turret);
            robotCamera.set(robot, camera);
            field(Turret.class, "limelight").set(turret, camera);
            teleop.attach(robot);
            field(DebugNew.class, "target").set(teleop, goal);
            updateTurret.setAccessible(true);
            double now = System.nanoTime() * 1e-9;
            aim.reset(now - 3);
            assertEquals(5, aim.update(50, true, true, 0, now - 2), 1e-9);
            backdateSettling();
            turret.setYaw(Math.toRadians(-5));
            settleAtCommandedYaw();
        }

        void update() throws Exception {
            teleop.sampleButtons();
            try {
                updateTurret.invoke(teleop, pose, 0);
            } catch (InvocationTargetException error) {
                if (error.getCause() instanceof AssertionError) throw (AssertionError) error.getCause();
                throw error;
            }
        }

        void backdateSettling() throws Exception {
            field(HybridAim.class, "settledSince").setDouble(aim, System.nanoTime() * 1e-9 - 1);
        }

        void settleAtCommandedYaw() throws Exception {
            field(Turret.class, "estimatedAngleDegrees").setDouble(turret,
                    Turret.centerAngleDegrees + Math.toDegrees(turret.getYaw()));
        }

        void settleAtNominalGoal() throws Exception {
            field(Turret.class, "estimatedAngleDegrees").setDouble(turret, Turret.centerAngleDegrees - 5);
        }

        void assertPreMotionFrameRejected() throws Exception {
            // Probe through the real Turret/HybridAim gate with mechanical
            // settling satisfied, so only frame capture timing can reject it.
            settleAtNominalGoal();
            turret.face(goal, pose, 0, goal);
            assertEquals(5, turret.getVisionOffsetDegrees(), 1e-9);
        }

        @Override
        public void close() throws Exception {
            robotTurret.set(robot, previousTurret);
            robotCamera.set(robot, previousCamera);
            HybridAim.txGain = previousGain;
            HybridAim.deadbandDeg = previousDeadband;
            HybridAim.maxOffsetDeg = previousLimit;
            Turret.turnLeadSeconds = previousLead;
            Turret.atTargetDeg = previousTolerance;
            DebugNew.manualTurretDegreesPerSecond = previousManualSpeed;
        }
    }

    private static Field field(Class<?> owner, String name) throws Exception {
        Field field = owner.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    private static class Camera extends Limelight {
        double frameAgeMs = 500;
        @Override public boolean isRunning() { return true; }
        @Override public void periodic() {}
        @Override public double getHiveTx(AprilTagCluster cluster) { return 10; }
        @Override public boolean isNewFrame() { return true; }
        @Override public double getFrameAgeMs() { return frameAgeMs; }
    }
}
