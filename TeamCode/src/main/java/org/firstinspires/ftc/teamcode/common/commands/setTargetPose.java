package org.firstinspires.ftc.teamcode.common.commands;

import org.firstinspires.ftc.teamcode.common.pathing.localization.Pose;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

import com.arcrobotics.ftclib.command.InstantCommand;

public class setTargetPose extends InstantCommand{
    public setTargetPose(Pose pose){
        super(() -> robotHardware.getInstance().neevPathing.setTargetPose(pose));
    }
}
