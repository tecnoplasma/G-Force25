package org.firstinspires.ftc.teamcode.common.subsystem;



import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.robot.sensors.Sensors;
import org.firstinspires.ftc.teamcode.common.util.MathUtils;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JActuator;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JSubsystem;
import org.jetbrains.annotations.NotNull;

public class hangSubsystem extends JSubsystem {
    robotHardware robot = robotHardware.getInstance();
    public double hangPos = 0;
    hangState state;
    public enum hangState{
        up,
        chill,
        down
    }
    public hangSubsystem() {
        state = hangState.chill;
    }

    @Override
    public void read(){

    }
    @Override
    public void periodic() {
        switch(state){
            case down:
                hangPos=robotConstants.hangDown;
                break;
            case up:
                hangPos=robotConstants.hangUp;
                break;
            case chill:
                hangPos=robotConstants.hangChill;
                break;
        }
    }
    @Override
    public void write() {
        robot.hangRight.setPosition(hangPos);
        robot.hangLeft.setPosition(hangPos);
    }


    @Override
    public void reset() {
        state = hangState.chill;
    }
    public void updateState(@NotNull hangState state) {
        this.state = state;
    }
    public hangState getHangState() {
        return state;
    }
}