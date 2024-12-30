package org.firstinspires.ftc.teamcode.common.commands.hangCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.hangSubsystem;

public class hangUp extends InstantCommand {
    public hangUp(){
        robotHardware.getInstance().hangSub.updateState(hangSubsystem.hangState.up);
    }
}
