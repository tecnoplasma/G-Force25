package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class slideToShut extends InstantCommand{
    public slideToShut(){
        super(() -> robotHardware.getInstance().linkageSub.setTargetPosition(0));
    }
}
