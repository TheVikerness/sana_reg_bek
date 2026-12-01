package org.firstinspires.ftc.teamcode.bobot.util;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.bobot.subsystem.Turret;

/** Keeps TeleOp's southern field target stable while the pose crosses the midpoint. */
public final class TeleOpTargetSelector {
    private Pose selectedTarget;

    public void reset() {
        selectedTarget = null;
    }

    /**
     * The previous side holds inside the inclusive midpoint +/- hysteresisInches band.
     * The first selection uses the original midpoint split. Invalid or nonpositive
     * widths disable hysteresis and immediately use that split again.
     */
    public Pose select(Pose pose, double hysteresisInches) {
        double width = Double.isFinite(hysteresisInches) && hysteresisInches > 0
                ? hysteresisInches : 0;
        double midpoint = AprilTagCluster.FIELD_MIDPOINT;
        if (selectedTarget == null || width == 0
                || (selectedTarget.x() < midpoint && pose.x() > midpoint + width)
                || (selectedTarget.x() >= midpoint && pose.x() < midpoint - width)) {
            selectedTarget = Turret.selectFieldTarget(pose, false);
        }
        return selectedTarget;
    }
}
