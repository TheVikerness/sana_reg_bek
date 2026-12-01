package org.firstinspires.ftc.teamcode.bobot.util;

import com.pedropathing.math.Pose;
import org.junit.Test;
import static org.junit.Assert.*;

public class TeleOpTargetSelectorTest {
    private static Pose pose(double x) {
        return new Pose(x, 120, 0);
    }

    private static void assertTarget(double expectedX, Pose target) {
        assertEquals(expectedX, target.x(), 0);
        assertEquals("TeleOp must keep using the southern target row", 60, target.y(), 0);
    }

    @Test public void firstSelectionUsesOriginalMidpointSplit() {
        assertTarget(58, new TeleOpTargetSelector().select(pose(71.99), 2));
        assertTarget(86, new TeleOpTargetSelector().select(pose(72), 2));
    }

    @Test public void westernTargetSurvivesJitterUntilUpperThresholdIsCrossed() {
        TeleOpTargetSelector selector = new TeleOpTargetSelector();
        assertTarget(58, selector.select(pose(71.9), 2));
        for (double x : new double[]{72.1, 71.95, 73.99, 74}) {
            assertTarget(58, selector.select(pose(x), 2));
        }
        assertTarget(86, selector.select(pose(74.001), 2));
        assertTarget(86, selector.select(pose(71.9), 2));
    }

    @Test public void easternTargetSurvivesJitterUntilLowerThresholdIsCrossed() {
        TeleOpTargetSelector selector = new TeleOpTargetSelector();
        assertTarget(86, selector.select(pose(72.1), 2));
        for (double x : new double[]{71.9, 72.05, 70.01, 70}) {
            assertTarget(86, selector.select(pose(x), 2));
        }
        assertTarget(58, selector.select(pose(69.999), 2));
        assertTarget(58, selector.select(pose(72.1), 2));
    }

    @Test public void resetForgetsPreviousSideInsideHysteresisBand() {
        TeleOpTargetSelector selector = new TeleOpTargetSelector();
        assertTarget(86, selector.select(pose(75), 2));
        assertTarget(86, selector.select(pose(71), 2));
        selector.reset();
        assertTarget(58, selector.select(pose(71), 2));
    }

    @Test public void zeroWidthRestoresOriginalSplitImmediately() {
        TeleOpTargetSelector selector = new TeleOpTargetSelector();
        assertTarget(58, selector.select(pose(71), 2));
        assertTarget(86, selector.select(pose(72), 0));
        assertTarget(58, selector.select(pose(71.99), 0));
    }

    @Test public void invalidWidthsCannotLatchAnUnreachableThreshold() {
        for (double width : new double[]{-1, Double.NaN,
                Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            TeleOpTargetSelector selector = new TeleOpTargetSelector();
            assertTarget(58, selector.select(pose(71), 2));
            assertTarget(86, selector.select(pose(72.01), width));
            assertTarget(58, selector.select(pose(71.99), width));
        }
    }

    @Test public void separateOpModesDoNotShareSelectedSide() {
        TeleOpTargetSelector first = new TeleOpTargetSelector();
        TeleOpTargetSelector second = new TeleOpTargetSelector();
        assertTarget(86, first.select(pose(75), 2));
        assertTarget(58, second.select(pose(71), 2));
        assertTarget(86, first.select(pose(71), 2));
    }
}
