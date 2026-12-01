package org.firstinspires.ftc.teamcode.bobot.teleop.comp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.bobot.teleop.tests.DebugNew;

@TeleOp(name = "Red", group = "Competition")
public class Red extends DebugNew {
    @Override
    protected boolean initialBlueAlliance() {
        return false;
    }
}
