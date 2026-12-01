package org.firstinspires.ftc.teamcode.bobot.util;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.bobot.teleop.tests.DebugNew;
import org.junit.Test;
import static org.junit.Assert.*;

public class DebugNewTargetSelectionTest {
    private static class DriverMode extends DebugNew {
        Pose select(double x) {
            return selectFieldTarget(new Pose(x, 100, 0));
        }
    }

    @Test public void driverTargetDoesNotSwitchForMidpointPoseJitter() {
        DriverMode mode = new DriverMode();
        assertEquals(58, mode.select(71).x(), 0);
        assertEquals(58, mode.select(72.5).x(), 0);
        assertEquals(86, mode.select(74.01).x(), 0);
        assertEquals(86, mode.select(71.5).x(), 0);
        assertEquals(58, mode.select(69.99).x(), 0);
    }
}
