package org.firstinspires.ftc.teamcode.bobot.auto.commands;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import java.util.function.LongSupplier;

/** Skips blocked paths without cancelling the surrounding autonomous sequence. */
@Config
public class PathSafety {
    public static long stallTimeMs = 1500;
    public static long maxPathTimeMs = 10000;

    private final LongSupplier nanoTime;
    private String lastSkip = "None";

    public PathSafety() {
        this(System::nanoTime);
    }

    PathSafety(LongSupplier nanoTime) {
        this.nanoTime = nanoTime;
    }

    public String getLastSkip() {
        return lastSkip;
    }

    public Command follow(Follower follower, Path path, String pathName) {
        return new FollowPathCommand(follower, path) {
            private long startedNanos;
            private long lastMovingNanos;
            private String failure;

            @Override
            public void initialize() {
                super.initialize();
                startedNanos = nanoTime.getAsLong();
                lastMovingNanos = startedNanos;
                failure = null;
            }

            @Override
            public boolean isFinished() {
                if (failure != null) return true;
                if (super.isFinished()) return true;

                long now = nanoTime.getAsLong();
                double speed = follower.velocity().toVector2D().magnitude();
                if (speed >= 1.0) lastMovingNanos = now;

                if ((now - startedNanos) / 1_000_000.0 >= Math.max(1, maxPathTimeMs)) {
                    failure = "timed out";
                } else if ((now - lastMovingNanos) / 1_000_000.0 >= Math.max(1, stallTimeMs)) {
                    failure = "stalled (< 1 in/s)";
                }
                return failure != null;
            }

            @Override
            public void end(boolean interrupted) {
                super.end(interrupted || failure != null);
                if (interrupted || failure != null) {
                    // SolversLib can hold on interruption; skipping must release that drive effort.
                    follower.stop();
                    follower.drivetrain.stop();
                }
                if (!interrupted && failure != null) {
                    lastSkip = pathName + ": " + failure;
                }
            }
        };
    }
}
