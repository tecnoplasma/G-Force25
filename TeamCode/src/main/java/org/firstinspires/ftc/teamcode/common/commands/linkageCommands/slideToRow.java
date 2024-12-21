package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class slideToRow extends InstantCommand{
    public slideToRow(int row){
        super(() -> robotHardware.getInstance().linkageSub.setSlideTargetRow(row));
    }
}
