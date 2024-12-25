package org.firstinspires.ftc.teamcode.common.commands.grabberCommands;


import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

import com.arcrobotics.ftclib.command.InstantCommand;

public class grabCmd extends InstantCommand{
    public grabCmd(){
        super(() -> robotHardware.getInstance().armSub.updateGrabberState(armSubsystem.grabberState.grab));
    }
}