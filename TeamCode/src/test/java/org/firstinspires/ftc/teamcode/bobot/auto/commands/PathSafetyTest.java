package org.firstinspires.ftc.teamcode.bobot.auto.commands;

import static org.junit.Assert.*;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.junit.Test;

import java.util.Collections;
import java.util.Map;

public class PathSafetyTest {
    private long now;
    private final FakeDrive drive = new FakeDrive();
    private final FakeFollower follower = new FakeFollower(drive);
    private final PathSafety safety = new PathSafety(() -> now);
    private final Path path = Paths.line(new Pose(0, 0, 0), new Pose(20, 0, 0)).constant(0);

    private Command command() {
        return safety.follow(follower, path, "test path");
    }

    private void atMs(long ms) {
        now = ms * 1_000_000L;
    }

    @Test
    public void stallStopsDriveAndContinuesSequence() {
        boolean[] continued = {false};
        SequentialCommandGroup routine = new SequentialCommandGroup(command(),
                new InstantCommand(() -> continued[0] = true));
        routine.initialize();
        atMs(1499);
        routine.execute();
        assertFalse(continued[0]);
        atMs(1500);
        routine.execute();
        assertTrue(continued[0]);
        assertFalse(follower.following());
        assertTrue(drive.stopped);
        assertTrue(safety.getLastSkip().contains("test path"));
        assertTrue(safety.getLastSkip().contains("stalled"));
    }

    @Test
    public void speedAtThresholdRefreshesStallTimer() {
        Command command = command();
        command.initialize();
        atMs(1400);
        follower.velocity = new Velocity(1, 0, 0);
        assertFalse(command.isFinished());
        atMs(2800);
        follower.velocity = new Velocity(0, -1, 0);
        assertFalse(command.isFinished());
        follower.velocity = Velocity.zero();
        atMs(4300);
        assertTrue(command.isFinished());
    }

    @Test
    public void vectorMagnitudeAllowsDiagonalMotion() {
        Command command = command();
        command.initialize();
        atMs(1400);
        follower.velocity = new Velocity(0.8, 0.8, 0);
        assertFalse(command.isFinished());
        atMs(2800);
        assertFalse(command.isFinished());
    }

    @Test
    public void lowTranslationalSpeedStillStallsWhileTurning() {
        Command command = command();
        command.initialize();
        atMs(1400);
        follower.velocity = new Velocity(0.99, 0, 1);
        assertFalse(command.isFinished());
        atMs(1500);
        assertTrue(command.isFinished());
    }

    @Test
    public void totalTimeoutStillAppliesWhileMoving() {
        Command command = command();
        command.initialize();
        for (int i = 1; i < 10; i++) {
            atMs(i * 1000);
            follower.velocity = new Velocity(2, 0, 0);
            assertFalse(command.isFinished());
        }
        atMs(10000);
        follower.velocity = new Velocity(2, 0, 0);
        assertTrue(command.isFinished());
        command.end(false);
        assertTrue(drive.stopped);
        assertTrue(safety.getLastSkip().contains("timed out"));
    }

    @Test
    public void successfulCompletionPreservesHoldAndRestoresConfiguration() {
        follower.holdEnd.set(false);
        Command command = command();
        command.initialize();
        assertTrue(follower.holdEnd.get());
        atMs(10000);
        follower.busy = false;
        follower.following = false;
        follower.holding = true;
        assertTrue(command.isFinished());
        command.end(false);
        assertTrue(follower.holding());
        assertFalse(drive.stopped);
        assertFalse(follower.holdEnd.get());
        assertEquals("None", safety.getLastSkip());
    }

    @Test
    public void cancellationStopsWithoutReportingSkip() {
        Command command = command();
        command.initialize();
        command.end(true);
        assertTrue(drive.stopped);
        assertFalse(follower.following());
        assertFalse(follower.holding());
        assertEquals("None", safety.getLastSkip());
    }

    @Test
    public void reusedCommandResetsItsTimersAndFailure() {
        Command command = command();
        command.initialize();
        atMs(1500);
        assertTrue(command.isFinished());
        command.end(false);
        atMs(5000);
        command.initialize();
        assertFalse(command.isFinished());
        atMs(6499);
        assertFalse(command.isFinished());
        atMs(6500);
        assertTrue(command.isFinished());
    }

    private static class FakeFollower extends Follower {
        Pose pose = new Pose(0, 0, 0);
        Velocity velocity = Velocity.zero();
        boolean busy = true;
        boolean following;
        boolean holding;

        FakeFollower(Drivetrain drive) { super(null, drive, null); }
        @Override public Pose pose() { return pose; }
        @Override public Velocity velocity() { return velocity; }
        @Override public boolean isBusy() { return busy; }
        @Override public boolean following() { return following; }
        @Override public boolean holding() { return holding; }
        @Override public void follow(Path path) { following = true; holding = false; busy = true; }
        @Override public void hold(Pose pose) { following = false; holding = true; }
        @Override public void stop() { following = false; holding = false; }
    }

    private static class FakeDrive implements Drivetrain {
        boolean stopped;
        @Override public void drive(DrivePowers powers, boolean manual) { stopped = false; }
        @Override public double maxScaling(DrivePowers current, DrivePowers delta) { return 1; }
        @Override public void stop() { stopped = true; }
        @Override public void stop(boolean brake) { stop(); }
        @Override public Map<String, Object> debug() { return Collections.emptyMap(); }
        @Override public double interpolateVelocity(double xRadius, double yRadius, double theta) { return 1; }
    }
}
