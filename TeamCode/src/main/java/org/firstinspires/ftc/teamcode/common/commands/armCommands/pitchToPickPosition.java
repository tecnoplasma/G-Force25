package org.firstinspires.ftc.teamcode.common.commands.armCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

public class pitchToPickPosition extends InstantCommand{
    public pitchToPickPosition(){
        super(() -> robotHardware.getInstance().armSub.updatePitchState(armSubsystem.armState.pick));
    }
}