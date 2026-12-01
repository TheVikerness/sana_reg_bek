package org.firstinspires.ftc.teamcode.bobot.auto.comp;

import static org.firstinspires.ftc.teamcode.bobot.auto.commands.RobotCommands.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.bobot.RobotNew;
import org.firstinspires.ftc.teamcode.bobot.auto.commands.PathSafety;
import org.firstinspires.ftc.teamcode.bobot.auto.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.bobot.subsystem.Turret;
import org.firstinspires.ftc.teamcode.bobot.util.ShooterDistance;

@Autonomous(name = "Auto Stable 3 Tips")
public class auto_stable3_tips extends LinearOpMode {
    private RobotNew r;
    private Follower follower;
    private final PathSafety pathSafety = new PathSafety();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(19.5, 7.5, 180);
    private final Pose path1 = poseFactory.of(7.5, 7.5, 180);
    private final Pose point2 = poseFactory.of(46.5, 120, 90);
    private final Pose point2Control1 = poseFactory.of(25, 15, 0);
    private final Pose point2Control2 = poseFactory.of(25, 124, 0);
    private final Pose point2Segment1Heading = poseFactory.of(46.5, 120, 180);
    private final Pose point2Segment2Start = poseFactory.of(46.5, 120, 180);
    private final Pose point2Segment2End = poseFactory.of(46.5, 120, 75);
    private final Pose point2Segment4Start = poseFactory.of(46.5, 120, 73.4365);
    private final Pose point2Segment4End = poseFactory.of(46.5, 120, 90);
    private final Pose point3 = poseFactory.of(46.5, 127.5, 90);
    private final Pose point4 = poseFactory.of(18, 72, 180);
    private final Pose point4Control1 = poseFactory.of(38, 110, 0);
    private final Pose point4Control2 = poseFactory.of(26, 69, 0);
    private final Pose point4Segment1Start = poseFactory.of(18, 72, 90);
    private final Pose point4Segment1End = poseFactory.of(18, 72, 67);
    private final Pose point4Segment3Start = poseFactory.of(18, 72, 64.8239);
    private final Pose point4Segment3End = poseFactory.of(18, 72, 180);
    private final Pose point5 = poseFactory.of(8, 72, 180);
    private final Pose point6 = poseFactory.of(38, 22, -59.0362);
    private final Pose point6Segment1Heading = poseFactory.of(38, 22, 180);
    private final Pose point6Segment2Start = poseFactory.of(38, 22, 180);
    private final Pose point6Segment2End = poseFactory.of(38, 22, 300);
    private final Pose point7Start = poseFactory.of(38, 22, 300);
    private final Pose point7 = poseFactory.of(21.5, 46.5, 180);
    private final Pose point8 = poseFactory.of(14.5, 46.5, 180);
    private final Pose point9Start = poseFactory.of(14.5, 46.5, 180);
    private final Pose point9 = poseFactory.of(45, 22.5, 115);
    private final Pose point10 = poseFactory.of(14, 94, 113.4399);

    private SequentialCommandGroup autoRoutine() {
        return new SequentialCommandGroup(

                RobotCommands.idle(r)
        );
    }

    @Override
    public void runOpMode() {
        r = RobotNew.getInstance();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        try {
            r.init(hardwareMap, start);
            follower = r.drive.getFollower();
            follower.update();

            waitForStart();
            if (isStopRequested()) return;
            r.limelight.resetAprilTagDetection();

            CommandScheduler scheduler = CommandScheduler.getInstance();
            SequentialCommandGroup routine = autoRoutine();
            scheduler.unregisterSubsystem(r.drive);
            try {
                r.turret.on();
                scheduler.schedule(routine);
                long lastTelemetryNanos = System.nanoTime() - 100_000_000L;
                while (opModeIsActive()) {
                    follower.update();
                    Pose pose = follower.pose();
                    Pose target = Turret.selectFieldTarget(pose);
                    r.shooter.setTargetTPS(ShooterDistance.targetTPS(pose.distance(target)));
                    r.turret.face(target, pose, follower.velocity().omega);
                    scheduler.run();
                    r.rgb.periodic();

                    long now = System.nanoTime();
                    if (now - lastTelemetryNanos >= 100_000_000L) {
                        lastTelemetryNanos = now;
                        telemetry.addData("Pose", pose);
                        telemetry.addData("Last skipped path", pathSafety.getLastSkip());
                        telemetry.addData("Limelight connected", r.limelight.isConnected());
                        telemetry.addData("Limelight running", r.limelight.isRunning());
                        telemetry.addData("AprilTag detected since reset", r.limelight.hasDetectedAprilTag());
                        telemetry.addData("Vision offset (deg)", r.turret.getVisionOffsetDegrees());
                        telemetry.addData("Vision tags", r.turret.seesTags());
                        telemetry.addData("Vision frame age (ms)", r.limelight.getFrameAgeMs());
                        telemetry.addData("Distance to goal (in)", "%.2f", pose.distance(target));
                        telemetry.addData("Shooter TPS", "%.0f / %.0f",
                                r.shooter.getVel(), r.shooter.getActiveTargetTPS());
                        telemetry.update();
                    }
                }
            } finally {
                r.turret.off();
                try {
                    scheduler.cancelAll();
                    follower.stop();
                    follower.update();
                    r.saveEnd();
                    r.turnOff();
                } finally {
                    scheduler.registerSubsystem(r.drive);
                }
            }
        } finally {
            r.rgb.idle();
            r.limelight.stop();
        }
    }

    public Command path1() {
        return pathSafety.follow(follower, Paths.line(start, path1).linear(start, path1), "path1");
    }

    public Command path2() {
        return pathSafety.follow(follower, Paths.curve(path1, point2Control1, point2Control2, point2)
                .heading(Interpolator.piecewise()
                        .until(0.12, Interpolator.constant(point2Segment1Heading))
                        .until(0.24, Interpolator.linear(point2Segment2Start, point2Segment2End))
                        .until(0.8, Interpolator.tangent)
                        .until(1, Interpolator.linear(point2Segment4Start, point2Segment4End))), "path2");
    }

    public Command path3() {
        return pathSafety.follow(follower, Paths.line(point2, point3).tangent(), "path3");
    }

    public Command path4() {
        return pathSafety.follow(follower, Paths.curve(point3, point4Control1, point4Control2, point4)
                .heading(Interpolator.piecewise()
                        .until(0.15, Interpolator.linear(point4Segment1Start, point4Segment1End))
                        .until(0.72, Interpolator.tangent.reverse())
                        .until(1, Interpolator.linear(point4Segment3Start, point4Segment3End))), "path4");
    }

    public Command path5() {
        return pathSafety.follow(follower, Paths.line(point4, point5).constant(point5), "path5");
    }

    public Command path6() {
        return pathSafety.follow(follower, Paths.line(point5, point6)
                .heading(Interpolator.piecewise()
                        .until(0.15, Interpolator.constant(point6Segment1Heading))
                        .until(0.5, Interpolator.linear(point6Segment2Start, point6Segment2End))
                        .until(1, Interpolator.tangent)), "path6");
    }

    public Command path7() {
        return pathSafety.follow(follower, Paths.line(point7Start, point7).linear(point7Start, point7), "path7");
    }

    public Command path8() {
        return pathSafety.follow(follower, Paths.line(point7, point8).constant(point8), "path8");
    }

    public Command path9() {
        return pathSafety.follow(follower, Paths.line(point9Start, point9).linear(point9Start, point9), "path9");
    }

    public Command path10() {
        return pathSafety.follow(follower, Paths.line(point9, point10).tangent(), "path10");
    }
}
