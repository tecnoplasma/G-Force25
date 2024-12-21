package org.firstinspires.ftc.teamcode.common.commands.armCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class setRollAngle extends InstantCommand{
    public setRollAngle(double angle){
        super(() -> robotHardware.getInstance().armSub.setRollAngle(angle));
    }
}

