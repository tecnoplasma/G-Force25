package org.firstinspires.ftc.teamcode.common.commands.armCommands;


import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.armSubsystem;

public class pivotToRearrangePosition extends InstantCommand{
    public pivotToRearrangePosition(){
        super(() -> robotHardware.getInstance().armSub.updatePivotState(armSubsystem.armState.rearrange));
    }
}
