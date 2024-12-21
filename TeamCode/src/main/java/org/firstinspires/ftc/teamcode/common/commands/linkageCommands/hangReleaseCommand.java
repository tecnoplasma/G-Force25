package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;


import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.controller.PIDController;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JActuator;

public class hangReleaseCommand extends InstantCommand{
    public hangReleaseCommand(){
        super(() -> hangRelease());
    }
    public static void hangRelease(){
        robotHardware.getInstance().lift.setFeedforward(JActuator.FeedforwardMode.CONSTANT,0.1);
        robotHardware.getInstance().lift.setPIDController(new PIDController(0.0005, 0, 0.000485));
        robotHardware.getInstance().linkageSub.setSlideTargetRow(4);
    }
}