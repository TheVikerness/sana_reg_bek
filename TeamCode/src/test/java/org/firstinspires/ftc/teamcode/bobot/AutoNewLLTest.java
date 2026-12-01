package org.firstinspires.ftc.teamcode.bobot;

import org.firstinspires.ftc.teamcode.bobot.auto.comp.auto_new_LL;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

public class AutoNewLLTest {
    @Test
    public void routineCanBeConstructedWithoutConflictingRequirements() throws Exception {
        auto_new_LL auto = new auto_new_LL();
        Field robot = auto_new_LL.class.getDeclaredField("r");
        robot.setAccessible(true);
        robot.set(auto, RobotNew.getInstance());
        Method routine = auto_new_LL.class.getDeclaredMethod("autoRoutine");
        routine.setAccessible(true);
        routine.invoke(auto);
    }
}
