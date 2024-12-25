package org.firstinspires.ftc.teamcode.common.commands.armCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

public class pivotToPickPosition extends InstantCommand{
    public pivotToPickPosition(){
        super(() -> robotHardware.getInstance().armSub.updatePivotState(armSubsystem.armState.pick));
    }
}

