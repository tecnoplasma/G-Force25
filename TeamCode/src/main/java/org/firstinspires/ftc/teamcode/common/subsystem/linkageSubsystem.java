package org.firstinspires.ftc.teamcode.common.subsystem;



import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.robot.sensors.Potentiometer;
import org.firstinspires.ftc.teamcode.common.robot.sensors.Sensors;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JSubsystem;
import org.jetbrains.annotations.NotNull;

import java.util.ArrayList;

public class linkageSubsystem extends JSubsystem {
    robotHardware robot = robotHardware.getInstance();
    private double linkCurrentAngle = 0;
    private double linkTargetAngle = 0;
    linkageState state = linkageState.up;
    public enum linkageState{
        down,
        up
    }
    public linkageSubsystem() {
    }

    @Override
    public void read(){
        robot.linkage.read();
    }
    @Override
    public void periodic() {
        switch(state){
            case down:
                linkTargetAngle = robotConstants.linkageDown;
                break;
            case up:
                linkTargetAngle = robotConstants.linkageUp;
                break;
        }
        robot.linkage.setTargetPosition(linkTargetAngle);
        robot.linkage.periodic();
    }
    @Override
    public void write() {
        robot.linkage.write();
    }


    @Override
    public void reset() {
        state = linkageState.up;
    }
    public void updateState(@NotNull linkageSubsystem.linkageState state) {
        this.state = state;
    }

}