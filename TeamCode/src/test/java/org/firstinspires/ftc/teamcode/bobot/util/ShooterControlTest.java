package org.firstinspires.ftc.teamcode.bobot.util;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.bobot.RobotNew.ShooterNew;
import org.junit.Test;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import static org.junit.Assert.*;

public class ShooterControlTest {
    private static void field(ShooterNew shooter, String name, Object value) throws Exception {
        Field field = ShooterNew.class.getDeclaredField(name);
        field.setAccessible(true);
        field.set(shooter, value);
    }

    private ShooterNew runningShooter() {
        ShooterNew shooter = new ShooterNew();
        DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("getVelocity")) return 1000.0;
                    return null;
                });
        shooter.l = motor;
        shooter.r = motor;
        shooter.turnOn();
        return shooter;
    }

    @Test public void smallMovingTargetsPreserveIntegralAndDoNotKickDerivative() throws Exception {
        double p = ShooterNew.kP, i = ShooterNew.kI, d = ShooterNew.kD;
        double s = ShooterNew.kS, v = ShooterNew.kV;
        boolean compensation = ShooterNew.volComp;
        try {
            ShooterNew.kP = 0; ShooterNew.kI = 0.001; ShooterNew.kD = 0.001;
            ShooterNew.kS = 0; ShooterNew.kV = 0; ShooterNew.volComp = false;
            ShooterNew shooter = runningShooter();
            shooter.setTargetTPS(1101);
            field(shooter, "previousTarget", 1100.0);
            field(shooter, "integral", 100.0);
            field(shooter, "lastVelocity", 1000.0);
            field(shooter, "lastTime", System.nanoTime() - 20_000_000L);
            shooter.periodic();
            assertTrue("Small target change must retain accumulated correction", shooter.power >= 0.1);
            assertTrue("Setpoint changes must not cause derivative kick", shooter.power < 0.12);
        } finally {
            ShooterNew.kP = p; ShooterNew.kI = i; ShooterNew.kD = d;
            ShooterNew.kS = s; ShooterNew.kV = v; ShooterNew.volComp = compensation;
        }
    }

    @Test public void readinessUsesOffsetAndRejectsStandby() {
        double offset = ShooterNew.offsetTuner;
        try {
            ShooterNew.offsetTuner = 150;
            ShooterNew shooter = runningShooter();
            shooter.setTargetTPS(1000);
            shooter.currentVelocity = 1150;
            assertTrue(shooter.isShooterAtTarget());
            shooter.setStandby(true);
            assertFalse(shooter.isShooterAtTarget());
        } finally { ShooterNew.offsetTuner = offset; }
    }

    @Test public void unmeasuredVelocityCannotAppearReady() {
        assertTrue(Double.isNaN(new ShooterNew().getVel()));
    }

    @Test public void voltageCompensationScalesFeedforwardUpAtLowerVoltage() throws Exception {
        double p = ShooterNew.kP, i = ShooterNew.kI, d = ShooterNew.kD;
        double s = ShooterNew.kS, v = ShooterNew.kV, nominal = ShooterNew.nominalVoltage;
        boolean compensation = ShooterNew.volComp;
        try {
            ShooterNew.kP = 0; ShooterNew.kI = 0; ShooterNew.kD = 0;
            ShooterNew.kS = 0.2; ShooterNew.kV = 0;
            ShooterNew.nominalVoltage = 12; ShooterNew.volComp = true;
            ShooterNew shooter = new ShooterNew() {
                @Override public double getVoltage() { return 10; }
            };
            ShooterNew hardware = runningShooter();
            shooter.l = hardware.l; shooter.r = hardware.r;
            shooter.turnOn();
            shooter.setTargetTPS(1000);
            field(shooter, "lastTime", System.nanoTime() - 20_000_000L);
            shooter.periodic();
            assertEquals(0.24, shooter.power, 1e-9);
        } finally {
            ShooterNew.kP = p; ShooterNew.kI = i; ShooterNew.kD = d;
            ShooterNew.kS = s; ShooterNew.kV = v;
            ShooterNew.nominalVoltage = nominal; ShooterNew.volComp = compensation;
        }
    }

    @Test public void shooterEnableStateIsPerInstance() throws Exception {
        ShooterNew first = runningShooter();
        ShooterNew second = new ShooterNew();
        field(first, "stopper", Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class}, (proxy, method, args) -> null));
        second.turnOn();
        first.turnOff();
        assertTrue(second.isOn());
    }
}
