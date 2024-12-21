package org.firstinspires.ftc.teamcode.common.commands.armCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

public class pitchToDropPosition extends InstantCommand{
    public pitchToDropPosition(){
        super(() -> robotHardware.getInstance().armSub.updatePitchState(armSubsystem.armState.drop));
    }
}