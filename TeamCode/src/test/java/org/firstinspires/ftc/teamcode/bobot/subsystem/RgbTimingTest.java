package org.firstinspires.ftc.teamcode.bobot.subsystem;

import com.qualcomm.robotcore.hardware.Servo;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import org.junit.Test;
import static org.junit.Assert.*;

public class RgbTimingTest {
    @Test public void afterShootStillReachesIdle() throws Exception {
        Rgb rgb = new Rgb();
        double[] position = {-1};
        Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class}, (proxy, method, args) -> {
                    if (method.getName().equals("setPosition")) position[0] = (double) args[0];
                    return null;
                });
        Field output = Rgb.class.getDeclaredField("servo");
        output.setAccessible(true);
        output.set(rgb, servo);
        Field timer = Rgb.class.getDeclaredField("shootPressedAt");
        timer.setAccessible(true);
        timer.setLong(rgb, System.nanoTime() - 1_500_000_000L);
        rgb.periodic();
        assertEquals(0.5, position[0], 0);
        assertTrue("After-shot indication must retain the shot timer", timer.getLong(rgb) >= 0);
        timer.setLong(rgb, System.nanoTime() - 2_100_000_000L);
        rgb.periodic();
        assertEquals(0, position[0], 0);
    }
}
