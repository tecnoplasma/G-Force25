package org.firstinspires.ftc.teamcode.common.commands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.common.pathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;

public class setDontUseFollower extends InstantCommand{
    public setDontUseFollower(boolean bigboyboolean){
        super(() -> robotHardware.getInstance().follower.setDontUseFollower(bigboyboolean));
    }
}
