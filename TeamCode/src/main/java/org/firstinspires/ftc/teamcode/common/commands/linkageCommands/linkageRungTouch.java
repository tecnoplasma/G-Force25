package org.firstinspires.ftc.teamcode.common.commands.linkageCommands;

import com.arcrobotics.ftclib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.subsystem.linkageSubsystem;

public class linkageRungTouch extends InstantCommand {
    public linkageRungTouch(){
        super(() -> {
            robotHardware.getInstance().linkageSub.updateState(linkageSubsystem.linkageState.rungtouch);
        });
    }
}
