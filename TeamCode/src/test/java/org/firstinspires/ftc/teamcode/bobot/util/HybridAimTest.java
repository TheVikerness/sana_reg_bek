package org.firstinspires.ftc.teamcode.bobot.util;

import org.junit.Test;
import org.junit.Before;
import org.junit.After;
import static org.junit.Assert.*;

public class HybridAimTest {
    private double gain, deadband, limit;

    @Before public void configureReferenceFixture() {
        gain = HybridAim.txGain;
        deadband = HybridAim.deadbandDeg;
        limit = HybridAim.maxOffsetDeg;
        HybridAim.txGain = 0.15;
        HybridAim.deadbandDeg = 0.75;
        HybridAim.maxOffsetDeg = 25;
    }

    @After public void restoreConfiguration() {
        HybridAim.txGain = gain;
        HybridAim.deadbandDeg = deadband;
        HybridAim.maxOffsetDeg = limit;
    }

    @Test public void learnsOnlyFromNewSettledFramesAndHoldsWhenLost() {
        HybridAim aim = new HybridAim();
        assertEquals(0, aim.update(10, true, false, 50, 0), 0);
        assertEquals(0, aim.update(10, true, true, 50, 0.04), 0);
        assertEquals(1.5, aim.update(10, true, true, 50, 0.06), 1e-9);
        assertEquals(1.5, aim.update(10, false, true, 50, 1), 1e-9);
        assertEquals(1.5, aim.update(Double.NaN, true, true, 50, 2), 1e-9);
        aim.reset(3);
        assertEquals(0, aim.getOffset(), 0);
    }

    @Test public void deadbandAndLimitsMatchReference() {
        HybridAim aim = new HybridAim();
        assertEquals(0, aim.update(0.75, true, true, 0, 1), 0);
        assertEquals(25, aim.update(200, true, true, 0, 2), 0);
        assertEquals(-25, aim.update(-400, true, true, 0, 3), 0);
    }

    @Test public void invalidatingSettlingPreservesOffsetAndRejectsManualMotionFrame() {
        HybridAim aim = new HybridAim();
        assertEquals(1.5, aim.update(10, true, true, 80, 1), 1e-9);

        aim.invalidateSettling(2);

        assertEquals(1.5, aim.getOffset(), 1e-9);
        // The frame was captured before release, while the manual bias was changing.
        assertEquals(1.5, aim.update(-7.2, true, true, 80, 2.02), 1e-9);
    }

    @Test public void releaseRejectsEarlierFramesAndFreshSettledFramesResumeLearning() {
        HybridAim aim = new HybridAim();
        assertEquals(1.5, aim.update(10, true, true, 80, 1), 1e-9);
        aim.invalidateSettling(1.98);
        aim.invalidateSettling(2);

        // Captured after the last manual loop, but before the release loop.
        assertEquals(1.5, aim.update(10, true, true, 10, 2.005), 1e-9);
        // Captured after release, with a settled turret and a genuine residual error.
        assertEquals(1.8, aim.update(2, true, true, 80, 2.081), 1e-9);
    }

    @Test public void repeatedInvalidationWaitsForTheLastManualMovement() {
        HybridAim aim = new HybridAim();
        assertEquals(1.5, aim.update(10, true, true, 80, 1), 1e-9);
        aim.invalidateSettling(2);
        aim.invalidateSettling(2.06);

        assertEquals(1.5, aim.update(10, true, true, 80, 2.081), 1e-9);
        aim.invalidateSettling(2.1);
        assertEquals(1.5, aim.update(10, true, true, 80, 2.15), 1e-9);
        assertEquals(1.8, aim.update(2, true, true, 80, 2.181), 1e-9);
    }

    @Test public void clustersMatchReferenceHiveCoordinates() {
        assertTrue(AprilTagCluster.forTarget(53, 58).contains(34));
        assertTrue(AprilTagCluster.forTarget(53, 81).contains(30));
        assertTrue(AprilTagCluster.forTarget(85, 58).contains(38));
        assertTrue(AprilTagCluster.forTarget(85, 81).contains(45));
        assertFalse(AprilTagCluster.forTarget(53, 58).contains(30));
    }
}
