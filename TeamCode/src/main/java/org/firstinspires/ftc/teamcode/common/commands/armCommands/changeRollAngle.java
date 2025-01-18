package org.firstinspires.ftc.teamcode.common.commands.armCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class changeRollAngle extends InstantCommand{
    public changeRollAngle(double angle){
        super(() -> robotHardware.getInstance().armSub.changeRollAngle(angle));
    }
}

