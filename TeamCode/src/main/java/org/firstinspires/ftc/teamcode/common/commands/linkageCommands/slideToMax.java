package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class slideToMax extends InstantCommand{
    public slideToMax(){
        super(() -> robotHardware.getInstance().linkageSub.setTargetPosition(robotConstants.slideRowMax));
    }
}
