package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class hangCommand extends InstantCommand{
    public hangCommand(){
        super(() -> hang());
    }
    public static void hang(){
        robotHardware.getInstance().linkageSub.setFeedForward(robotConstants.slideFFHang);
        robotHardware.getInstance().linkageSub.setTargetPosition(0);
    }
}