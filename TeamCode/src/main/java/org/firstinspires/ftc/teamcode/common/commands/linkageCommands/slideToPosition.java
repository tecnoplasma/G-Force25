package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class slideToPosition extends InstantCommand{
    public slideToPosition(int row){
        super(() -> robotHardware.getInstance().linkageSub.setTargetPosition(row));
    }
}
