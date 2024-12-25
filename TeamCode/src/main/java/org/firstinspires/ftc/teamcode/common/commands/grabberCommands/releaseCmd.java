package org.firstinspires.ftc.teamcode.common.commands.grabberCommands;


import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

import com.arcrobotics.ftclib.command.InstantCommand;

public class releaseCmd extends InstantCommand{
    public releaseCmd(){
        super(() -> robotHardware.getInstance().armSub.updateGrabberState(armSubsystem.grabberState.release));
    }
}