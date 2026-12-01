package org.firstinspires.ftc.teamcode.bobot.teleop.comp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.bobot.teleop.tests.DebugNew;

@TeleOp(name = "Blue", group = "Competition")
public class Blue extends DebugNew {
    @Override
    protected boolean initialBlueAlliance() {
        return true;
    }
}
