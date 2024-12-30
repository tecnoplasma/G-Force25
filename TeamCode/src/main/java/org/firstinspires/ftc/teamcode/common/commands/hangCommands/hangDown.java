package org.firstinspires.ftc.teamcode.common.commands.hangCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.hangSubsystem;

public class hangDown extends InstantCommand {
    public hangDown(){
        robotHardware.getInstance().hangSub.updateState(hangSubsystem.hangState.down);
    }
}
