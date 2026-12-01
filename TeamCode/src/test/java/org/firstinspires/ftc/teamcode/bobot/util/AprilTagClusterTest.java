package org.firstinspires.ftc.teamcode.bobot.util;

import org.junit.Test;
import static org.junit.Assert.*;

public class AprilTagClusterTest {
    @Test public void targetAndTagRegionsAgreeNearFieldCenter() {
        assertEquals(AprilTagCluster.RED_AUDIENCE, AprilTagCluster.forTarget(71, 71));
        assertEquals(AprilTagCluster.BLUE_AUDIENCE, AprilTagCluster.forTarget(72, 71));
        assertEquals(AprilTagCluster.RED, AprilTagCluster.forTarget(71, 72));
        assertEquals(AprilTagCluster.BLUE, AprilTagCluster.forTarget(72, 72));
    }
}
