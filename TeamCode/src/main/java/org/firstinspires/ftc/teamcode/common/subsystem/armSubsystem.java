package org.firstinspires.ftc.teamcode.common.subsystem;

import org.firstinspires.ftc.teamcode.common.IntoTheDeepConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotConstants;
import org.firstinspires.ftc.teamcode.common.robot.robotHardware;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JActuator;
import org.firstinspires.ftc.teamcode.common.util.wrappers.JSubsystem;
import org.jetbrains.annotations.NotNull;

public class armSubsystem extends JSubsystem {
    robotHardware robot = robotHardware.getInstance();
    armState pivotState;
    armState pitchState;
    grabberState grabState;
    private double pitchTargetAngle;
    private double pivotTargetAngle;
    private double grabberPos;
    private double rollAngle = 0;
    private double targetRollAngle = 0;
    private double botVoltage = 12;

    public enum armState{
        wait,
        transfer,
        drop,
        rearrange,
    }
    public enum grabberState{
        grab,
        release
    }
    public armSubsystem() {
        if (IntoTheDeepConstants.IS_AUTO){
            pivotState = armState.transfer;
            pitchState = armState.transfer;
            grabState = grabberState.grab;
        }
        else {
            pivotState = armState.wait;
            pitchState = armState.wait;
            grabState = grabberState.release;
        }
    }

    @Override
    public void read(){

    }
    @Override
    public void periodic() {
        // TODO: wait and transfer values not put
        switch(pitchState){
            case wait:
                pitchTargetAngle = robotConstants.waitPitch;
                break;
            case transfer:
                pitchTargetAngle = robotConstants.transferPitch;
                break;
            case drop:
                pitchTargetAngle = robotConstants.dropPitch;
                break;
            case rearrange:
                pitchTargetAngle = robotConstants.rearrangePitch;
                break;
        }
        switch (pivotState){
            case wait:
                pivotTargetAngle = robotConstants.pivotWaitAngle;
                targetRollAngle = 0;
                break;
            case transfer:
                pivotTargetAngle = robotConstants.pivotTransferAngle;
                targetRollAngle = 0;
                break;
            case drop:
                pivotTargetAngle = getPivotAngle(pitchTargetAngle);
                targetRollAngle = rollAngle;
                break;
            case rearrange:
                pivotTargetAngle = robotConstants.pivotRearrangeAngle;
                targetRollAngle = 0;
                break;
        }
        switch(grabState){
            case release:
                grabberPos = robotConstants.releasePos;
                break;
            case grab:
                grabberPos = robotConstants.grabPos;
                break;
        }


    }
    @Override
    public void write() {

        robot.leftPitch.setAngle(pitchTargetAngle);
        robot.rightPitch.setAngle(pitchTargetAngle);
        robot.pivot.setAngle(pivotTargetAngle);
        robot.grabber.setPosition(grabberPos);
        robot.roll.setAngle(targetRollAngle);
    }
    @Override
    public void reset() {
        pitchState = armState.wait;
        pivotState = armState.wait;
        grabState = grabberState.release;

    }
    public boolean isReached(){
        return (robot.lift.hasReached());
    }
    private double getPivotAngle(double pitchAngle){
        return(Math.toRadians(90)+robotConstants.slideAngle-Math.toRadians(60)-pitchAngle);
    }

    public void setRollAngle(double angle){
        rollAngle = angle;
    }
    public double getRollAngle(){return rollAngle;}
    public void updatePitchState(@NotNull armSubsystem.armState state) {
        this.pitchState = state;
    }
    public void updatePivotState(@NotNull armSubsystem.armState state) {
        this.pivotState = state;
    }
    public void updateGrabberState(@NotNull armSubsystem.grabberState state) {
        this.grabState = state;
    }
    public grabberState getGrabState(){
        return grabState;
    }
    public armState getPivotState(){
        return pivotState;
    }
    public armState getPitchState(){
        return pitchState;
    }

}