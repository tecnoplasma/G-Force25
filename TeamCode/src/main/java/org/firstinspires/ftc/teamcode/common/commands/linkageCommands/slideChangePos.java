package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class slideChangePos extends InstantCommand{
    public slideChangePos(int row){
        super(() -> robotHardware.getInstance().linkageSub.changeTargetPosition(row));
    }
}
