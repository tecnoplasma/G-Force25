package org.firstinspires.ftc.teamcode.common.commands.armCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

public class pivotToDaysbeforedropPosition extends InstantCommand{
    public pivotToDaysbeforedropPosition(){
        super(() -> robotHardware.getInstance().armSub.updatePivotState(armSubsystem.armState.daysbeforedrop));
    }
}

